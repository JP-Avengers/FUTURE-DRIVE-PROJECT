"""Fragment registration library (Choi-Zhou-Koltun 2015 style, as in the Open3D reconstruction system) for an ARKit keyframe map.
All geometry is in the 'map frame'. A fragment is a group of consecutive keyframes treated as one rigid body; its correction G_f (4x4, map->map)
starts at identity, so every registration result is directly 'how much ARKit drifted between the two passes'."""
import sys, os, json, time, math
import numpy as np, cv2, open3d as o3d
from scipy.spatial.transform import Rotation as Rot, Slerp
from scipy.ndimage import median_filter
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c
reg = o3d.pipelines.registration

# ------------------------------------------------------------------ fragments
def cut_fragments(d, max_s=8.0, min_kf=4, jump_cm=1.0, jump_deg=1.0):
    """Cut the keyframe sequence into ARKit-rigid fragments: at implausible pose steps in the full-rate odometry (step much larger than the
    median-filtered motion around it) and at a maximum duration. -> list of keyframe index arrays, list of jump times"""
    od = d["odometry"]; to = od[:, 0]; p = od[:, 2:5]; q = Rot.from_quat(od[:, 5:9]); t = d["t"]
    dt = np.diff(to); st = np.linalg.norm(np.diff(p, axis=0), axis=1); ro = np.degrees((q[:-1].inv() * q[1:]).magnitude())
    v, w = st / np.maximum(dt, 1e-4), ro / np.maximum(dt, 1e-4)
    ex, exr = st - median_filter(v, 15) * dt, ro - median_filter(w, 15) * dt
    jumps = to[1:][(ex > jump_cm / 100) | (exr > jump_deg) | (dt > 0.5)]
    cuts = set(np.searchsorted(t, jumps).tolist())            # first keyframe at/after each jump starts a new fragment
    segs, cur = [], [0]
    for k in range(1, len(t)):
        if k in cuts or t[k] - t[cur[0]] > max_s: segs.append(np.array(cur)); cur = []
        cur.append(k)
    segs.append(np.array(cur))
    # merge tiny fragments into the previous one unless a jump separates them
    out = []
    for s in segs:
        if out and len(s) < min_kf and s[0] not in cuts: out[-1] = np.concatenate([out[-1], s])
        else: out.append(s)
    return out, jumps

# ------------------------------------------------------------------ clouds
class Frames:
    """depth + small colour of all keyframes in memory"""
    def __init__(self, d):
        self.d = d; fr = d["fr"]; self.K = d["K"]; n = len(fr["ids"])
        self.D = np.stack([cv2.imread(fr["depth"][k], cv2.IMREAD_UNCHANGED) for k in range(n)])          # uint16 mm
        self.C = None
    def color(self, k): return cv2.imread(self.d["fr"]["color"][k])[:, :, ::-1]

def frag_cloud(F, P, ks, vox=0.03, step=2, max_kf=24, zmax=3.5):
    """coloured, normal-oriented point cloud of one fragment (map frame, poses P)"""
    w, h, fx, fy, cx, cy = F.K; u, v = np.meshgrid(np.arange(step // 2, w, step), np.arange(step // 2, h, step))
    if len(ks) > max_kf: ks = ks[np.round(np.linspace(0, len(ks) - 1, max_kf)).astype(int)]
    pts, cols, cams = [], [], []
    for k in ks:
        D = F.D[k][v, u].astype(np.float32) / 1000.0
        # drop depth edges (mixed pixels smear between foreground and background)
        Df = F.D[k].astype(np.float32) / 1000.0; gx = np.abs(np.diff(Df, axis=1, prepend=Df[:, :1])); gy = np.abs(np.diff(Df, axis=0, prepend=Df[:1]))
        edge = cv2.dilate(((gx > 0.04 * Df) | (gy > 0.04 * Df)).astype(np.uint8), np.ones((3, 3), np.uint8))[v, u] > 0
        m = (D > 0.3) & (D < zmax) & ~edge
        if m.sum() < 50: continue
        z = D[m]; X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ P[k][:3, :3].T + P[k][:3, 3]
        pts.append(X); cols.append(F.color(k)[v, u][m] / 255.0); cams.append(np.broadcast_to(P[k][:3, 3], X.shape))
    pc = o3d.geometry.PointCloud()
    if not pts: return pc
    pc.points = o3d.utility.Vector3dVector(np.vstack(pts)); pc.colors = o3d.utility.Vector3dVector(np.vstack(cols))
    pc.normals = o3d.utility.Vector3dVector(np.vstack(cams))                      # carry the camera centre through the voxel average
    pc = pc.voxel_down_sample(vox); cam = np.asarray(pc.normals).copy()
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=vox * 3.5, max_nn=30))
    n = np.asarray(pc.normals); flip = np.einsum("ij,ij->i", n, cam - np.asarray(pc.points)) < 0; n[flip] *= -1
    pc.normals = o3d.utility.Vector3dVector(n)
    return pc

def vox_keys(pc, cell=0.25):
    """occupancy keys that include the dominant normal direction (so the two sides of a thin object do not count as overlap)"""
    X = np.asarray(pc.points); n = np.asarray(pc.normals); ax = np.argmax(np.abs(n), 1); sg = (n[np.arange(len(n)), ax] > 0).astype(np.int64)
    q = np.floor(X / cell).astype(np.int64) + 512
    return (((q[:, 0] * 1024 + q[:, 1]) * 1024 + q[:, 2]) * 6 + ax * 2 + sg)

def T_angle_deg(T): return float(np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1))))

# ------------------------------------------------------------------ dense verification (projective depth residual, BundleFusion style)
def kf_resid(F, Pa, Pb, ka, kb, grid=6):
    """median |depth difference| (m) of keyframe ka's points seen in keyframe kb, None if they do not see the same surface"""
    w, h, fx, fy, cx, cy = F.K; u, v = np.meshgrid(np.arange(grid // 2, w, grid), np.arange(grid // 2, h, grid)); u, v = u.ravel(), v.ravel()
    z = F.D[ka][v, u].astype(np.float32) / 1000.0; m = (z > 0.3) & (z < 3.5); z = z[m]
    if len(z) < 100: return None
    X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ Pa[:3, :3].T + Pa[:3, 3]
    Xc = (X - Pb[:3, 3]) @ Pb[:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
    uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
    inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
    if inb.sum() < 120: return None
    dd = F.D[kb][vv[inb], uu[inb]].astype(np.float32) / 1000.0; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); near = e < 0.4
    if near.sum() < 80 or near.mean() < 0.5: return None
    return float(np.median(e[near]))

def frag_resid(F, P, si, sj, Ti=None, Tj=None, m=4):
    """dense check between two fragments: median over keyframe pairs (both directions) of the projective depth residual. -> (median m, pairs)"""
    a = si[np.round(np.linspace(0, len(si) - 1, min(m, len(si)))).astype(int)]; b = sj[np.round(np.linspace(0, len(sj) - 1, min(m, len(sj)))).astype(int)]
    Ti = np.eye(4) if Ti is None else Ti; Tj = np.eye(4) if Tj is None else Tj; r = []
    for ka in a:
        for kb in b:
            e = kf_resid(F, Ti @ P[ka], Tj @ P[kb], ka, kb)
            if e is not None: r.append(e)
            e = kf_resid(F, Tj @ P[kb], Ti @ P[ka], kb, ka)
            if e is not None: r.append(e)
    return (float(np.median(r)), len(r)) if len(r) >= 2 else (None, len(r))

# ------------------------------------------------------------------ pairwise registration
def p2l_info(src, tgt, T, dist):
    """6x6 information matrix from point-to-PLANE residuals (order: rotation, translation; about the map origin, like Open3D's own).
    Unlike Open3D's point-to-point version it has no weight along directions the geometry cannot see (sliding on a wall).
    -> info (sum J^T J), n correspondences, eigenvalues of the normal covariance (ascending) + eigenvectors, centroid of the overlap"""
    s = o3d.geometry.PointCloud(src); s.transform(T)
    ev = reg.evaluate_registration(s, tgt, dist); cs = np.asarray(ev.correspondence_set)
    if len(cs) < 30: return np.zeros((6, 6)), len(cs), np.zeros(3), np.eye(3), np.zeros(3)
    q = np.asarray(tgt.points)[cs[:, 1]]; n = np.asarray(tgt.normals)[cs[:, 1]]; ns = np.asarray(s.normals)[cs[:, 0]]
    ok = np.einsum("ij,ij->i", n, ns) > 0.5; q, n = q[ok], n[ok]
    if len(q) < 30: return np.zeros((6, 6)), int(ok.sum()), np.zeros(3), np.eye(3), np.zeros(3)
    J = np.hstack([np.cross(q, n), n]); lam, vec = np.linalg.eigh(n.T @ n / len(n))
    return J.T @ J, len(q), lam, vec, q.mean(0)

def crop_overlap(a, b, r=0.35):
    da = np.asarray(a.compute_point_cloud_distance(b)); db = np.asarray(b.compute_point_cloud_distance(a))
    return a.select_by_index(np.nonzero(da < r)[0]), b.select_by_index(np.nonzero(db < r)[0])

def fpfh(pc, vox):
    return reg.compute_fpfh_feature(pc, o3d.geometry.KDTreeSearchParamHybrid(radius=vox * 5, max_nn=100))

def global_ransac(s, t, fs, ft, vox):
    dist = vox * 1.5
    return reg.registration_ransac_based_on_feature_matching(s, t, fs, ft, True, dist, reg.TransformationEstimationPointToPoint(False), 3,
        [reg.CorrespondenceCheckerBasedOnEdgeLength(0.9), reg.CorrespondenceCheckerBasedOnDistance(dist), reg.CorrespondenceCheckerBasedOnNormal(math.radians(30))],
        reg.RANSACConvergenceCriteria(40000, 0.999)).transformation

def icp_chain(s, t, T, dists, iters=30):
    est = reg.TransformationEstimationPointToPlane(reg.TukeyLoss(k=0.05))
    for dd in dists:
        est = reg.TransformationEstimationPointToPlane(reg.TukeyLoss(k=dd * 0.5))
        r = reg.registration_icp(s, t, dd, T, est, reg.ICPConvergenceCriteria(1e-6, 1e-6, iters)); T = r.transformation
    return T

def colored(s, t, T, dists, iters=30, lam=0.968):
    for dd in dists:
        try:
            r = reg.registration_colored_icp(s, t, dd, T, reg.TransformationEstimationForColoredICP(lambda_geometric=lam), reg.ICPConvergenceCriteria(1e-6, 1e-6, iters)); T = r.transformation
        except RuntimeError: break
    return T

def score(s, t, T, dist=0.04):
    r = reg.evaluate_registration(s, t, dist, T); return r.fitness, r.inlier_rmse

def register_pair(src, tgt, coarse=0.06, use_global=True, use_color=True, rng_seed=0):
    """source -> target correction (both clouds already in the map frame, so the ARKit guess is the identity).
    Tries (a) ARKit guess, (b) FPFH+RANSAC global registration; refines each with robust point-to-plane ICP, keeps the better, then coloured ICP."""
    s, t = crop_overlap(src, tgt)
    out = dict(ok=False, n_s=len(s.points), n_t=len(t.points))
    if len(s.points) < 400 or len(t.points) < 400: return out
    sc, tc = s.voxel_down_sample(coarse), t.voxel_down_sample(coarse)
    Ta = icp_chain(sc, tc, np.eye(4), (0.30, 0.15)); Ta = icp_chain(s, t, Ta, (0.08, 0.05)); fa, ra = score(s, t, Ta)
    T, which, fb = Ta, "arkit", None
    if use_global:
        o3d.utility.random.seed(rng_seed)
        Tb = global_ransac(sc, tc, fpfh(sc, coarse), fpfh(tc, coarse), coarse); Tb = icp_chain(s, t, Tb, (0.08, 0.05)); fb, rb = score(s, t, Tb)
        out["global_shift_cm"] = 100 * float(np.linalg.norm(Tb[:3, 3] - Ta[:3, 3])); out["global_ang"] = T_angle_deg(Tb @ np.linalg.inv(Ta))
        if fb > fa * 1.05: T, which = Tb, "global"
    Tg = T
    if use_color: T = colored(s, t, T, (0.045, 0.03))
    fit, rmse = score(s, t, T); info, n, lam, vec, c = p2l_info(s, t, T, 0.04)
    f0, r0 = score(s, t, np.eye(4))
    out.update(ok=True, T=np.asarray(T), T_geo=np.asarray(Tg), which=which, fit=fit, rmse=rmse, fit_arkit=fa, fit_global=fb, fit0=f0, rmse0=r0, info=info, n=n, lam=lam, vec=vec, c=c,
               info_o3d=reg.get_information_matrix_from_point_clouds(s, t, 0.04, T))
    return out
