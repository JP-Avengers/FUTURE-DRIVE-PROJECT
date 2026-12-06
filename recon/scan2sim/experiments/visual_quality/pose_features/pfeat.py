"""Feature-based loop constraints (BundleFusion-style) + robust pose graph for a Stray-Scanner job folder.
Experiment code, lives outside the repository.  Everything is in the engine's "map frame"; a pose is camera-optical -> map (4x4).

Stages
  1  anchors()        pick anchor keyframes (motion / time spaced)
  2  extract()        SIFT on the full-resolution video frame reduced to 960x720, keypoints lifted to 3D with the 256x192 LiDAR depth
  3  candidates()     anchor pairs from different passes (time gap > 20 s) whose (drifted) poses say the views overlap
  4  match_pair()     ratio test -> 3D-3D RANSAC + Kabsch -> spread / pose-prior checks
  5  refine_verify()  joint sparse (point-point) + dense (projective point-plane) refinement, dense verification, 6x6 information
  6  optimise()       pose graph over ALL keyframes: ARKit odometry edges (weakened at jumps), loop edges with a line-process style
                      robust weight, gravity (tilt) prior, sparse Gauss-Newton
"""
import os, sys, time, json, math
import numpy as np, cv2
from concurrent.futures import ThreadPoolExecutor
import scipy.sparse as sp
import scipy.sparse.linalg as spl

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c

IMG_W, IMG_H = 960, 720


# ───────────────────────── small SE(3) helpers
def inv(T):
    R, t = T[..., :3, :3], T[..., :3, 3]
    out = np.zeros_like(T); out[..., 3, 3] = 1
    Rt = np.swapaxes(R, -1, -2); out[..., :3, :3] = Rt; out[..., :3, 3] = -np.einsum("...ij,...j->...i", Rt, t)
    return out


def skew(v):
    v = np.asarray(v); z = np.zeros(v.shape[:-1])
    return np.stack([np.stack([z, -v[..., 2], v[..., 1]], -1), np.stack([v[..., 2], z, -v[..., 0]], -1), np.stack([-v[..., 1], v[..., 0], z], -1)], -2)


def so3_exp(w):
    w = np.asarray(w, float); th = np.linalg.norm(w, axis=-1)[..., None, None]; K = skew(w)
    small = th < 1e-8; th_s = np.where(small, 1.0, th)
    A = np.where(small, 1.0 - th ** 2 / 6, np.sin(th_s) / th_s); B = np.where(small, 0.5 - th ** 2 / 24, (1 - np.cos(th_s)) / th_s ** 2)
    return np.eye(3) + A * K + B * (K @ K)


def so3_log(R):
    R = np.asarray(R, float); c = np.clip((np.trace(R, axis1=-2, axis2=-1) - 1) / 2, -1, 1); th = np.arccos(c)
    v = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]], -1)
    s = np.sin(th); f = np.where(th < 1e-6, 0.5 + th ** 2 / 12, th / np.where(np.abs(s) < 1e-12, 1.0, 2 * s))
    return v * f[..., None]


def se3_apply(T, d):
    """T * Exp(d)  with d = (v, w), first order in v (enough for Gauss-Newton steps)"""
    out = T.copy(); R = T[..., :3, :3]
    out[..., :3, 3] = T[..., :3, 3] + np.einsum("...ij,...j->...i", R, d[..., :3]); out[..., :3, :3] = R @ so3_exp(d[..., 3:])
    return out


def rot_deg(R):
    return np.degrees(np.arccos(np.clip((np.trace(R, axis1=-2, axis2=-1) - 1) / 2, -1, 1)))


def kabsch(P, Q, w=None):
    """rigid T with  T P ~ Q   (P, Q: n x 3)"""
    if w is None: w = np.ones(len(P))
    w = w / w.sum(); cp, cq = (w[:, None] * P).sum(0), (w[:, None] * Q).sum(0)
    H = ((P - cp) * w[:, None]).T @ (Q - cq); U, S, Vt = np.linalg.svd(H); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T; T = np.eye(4); T[:3, :3] = R; T[:3, 3] = cq - R @ cp
    return T


# ───────────────────────── stage 1: anchors
def anchors(d, P, move=0.20, turn=12.0, dt=1.0, min_dt=0.0):
    """greedy: a new anchor once the camera moved `move` m, turned `turn` deg or `dt` s passed since the last one"""
    t = d["t"]; A = [0]
    for k in range(1, len(t)):
        a = A[-1]
        if t[k] - t[a] < min_dt: continue
        if (np.linalg.norm(P[k][:3, 3] - P[a][:3, 3]) > move or rot_deg(P[a][:3, :3].T @ P[k][:3, :3]) > turn or t[k] - t[a] > dt):
            A.append(k)
    return np.array(A)


# ───────────────────────── stage 2: features
def _video_iter(video, rows):
    """yield (row, RGB full frame) for sorted rows — sequential decode (exact), same idea as s2c.read_frames but streaming"""
    rows = sorted(set(int(r) for r in rows)); cap = cv2.VideoCapture(video); i = 0
    for r in rows:
        if r - i > 240:
            cap.set(cv2.CAP_PROP_POS_FRAMES, r - 45); i = int(round(cap.get(cv2.CAP_PROP_POS_FRAMES)))
            if i > r - 5 or i < 0: cap.release(); cap = cv2.VideoCapture(video); i = 0
        while i < r: cap.grab(); i += 1
        ok, f = cap.read(); i += 1
        if ok: yield r, f
    cap.release()


def depth_at(D, K, xy, img_w=IMG_W):
    """sample the depth image at image keypoints (pixel-centre convention). returns z (0 = rejected) and the 3D point in the camera frame.
    rejected: invalid depth in the 3x3 neighbourhood, depth edge (range in the neighbourhood > 3 cm + 4 %), out of [0.3, 4.5] m"""
    w, h, fx, fy, cx, cy = K; s = w / img_w
    u = (xy[:, 0] + 0.5) * s - 0.5; v = (xy[:, 1] + 0.5) * s - 0.5
    ui, vi = np.round(u).astype(int), np.round(v).astype(int); ok = (ui >= 1) & (ui < w - 1) & (vi >= 1) & (vi < h - 1)
    ui, vi = np.clip(ui, 1, w - 2), np.clip(vi, 1, h - 2)
    nb = np.stack([D[vi + a, ui + b] for a in (-1, 0, 1) for b in (-1, 0, 1)], 1)
    zmin, zmax = nb.min(1), nb.max(1); z0 = nb[:, 4]
    ok &= (zmin > 0.3) & (zmax < 4.5) & (zmax - zmin < 0.03 + 0.04 * z0)
    # bilinear inside the (valid, smooth) neighbourhood
    u0, v0 = np.clip(np.floor(u).astype(int), 0, w - 2), np.clip(np.floor(v).astype(int), 0, h - 2); a, b = np.clip(u - u0, 0, 1), np.clip(v - v0, 0, 1)
    z = D[v0, u0] * (1 - a) * (1 - b) + D[v0, u0 + 1] * a * (1 - b) + D[v0 + 1, u0] * (1 - a) * b + D[v0 + 1, u0 + 1] * a * b
    z = np.where(ok, z, 0.0)
    X = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], 1)
    return z.astype(np.float32), X.astype(np.float32)


def extract(d, A, nfeat=1500, workers=3, log=print):
    """SIFT (RootSIFT descriptors) on anchors; only keypoints with a usable LiDAR depth are kept.
    -> list of dict(xy (n,2) at 960x720, X (n,3) camera frame, desc (n,128) float32 unit norm, size (n,))"""
    cv2.setNumThreads(1)
    rows = d["row"][A]; by_row = {}
    for a, r in zip(A, rows): by_row.setdefault(int(r), []).append(int(a))
    tl = {}

    def one(k, gray):
        sift = cv2.SIFT_create(nfeatures=0, contrastThreshold=0.02)
        kp, des = sift.detectAndCompute(gray, None)
        if des is None or len(kp) == 0:
            return k, dict(xy=np.zeros((0, 2), np.float32), X=np.zeros((0, 3), np.float32), desc=np.zeros((0, 128), np.float32), size=np.zeros(0, np.float32))
        xy = np.array([p.pt for p in kp], np.float32); size = np.array([p.size for p in kp], np.float32); resp = np.array([p.response for p in kp])
        z, X = depth_at(s2c.depth(d, k), d["K"], xy); m = z > 0
        if m.sum() > nfeat:
            idx = np.nonzero(m)[0][np.argsort(-resp[m])[:nfeat]]; m = np.zeros(len(z), bool); m[idx] = True
        des = des[m].astype(np.float32); des /= np.maximum(des.sum(1, keepdims=True), 1e-6); des = np.sqrt(des)       # RootSIFT (unit L2)
        return k, dict(xy=xy[m], X=X[m], desc=des, size=size[m])

    out = {}; t0 = time.time(); futs = []
    with ThreadPoolExecutor(workers) as ex:
        for r, f in _video_iter(d["video"], by_row.keys()):
            gray = cv2.cvtColor(cv2.resize(f, (IMG_W, IMG_H), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
            for k in by_row[r]: futs.append(ex.submit(one, k, gray))
            while len(futs) > 4 * workers:
                k, o = futs.pop(0).result(); out[k] = o
        for f in futs:
            k, o = f.result(); out[k] = o
    cv2.setNumThreads(0)
    log(f"features: {len(out)} anchors, median {int(np.median([len(o['xy']) for o in out.values()]))} keypoints with depth, {time.time() - t0:.0f}s")
    return [out.get(int(a), dict(xy=np.zeros((0, 2), np.float32), X=np.zeros((0, 3), np.float32), desc=np.zeros((0, 128), np.float32), size=np.zeros(0, np.float32))) for a in A]


def save_feats(path, A, F):
    n = np.array([len(f["xy"]) for f in F]); np.savez(path, A=A, n=n, xy=np.concatenate([f["xy"] for f in F]), X=np.concatenate([f["X"] for f in F]),
                                                      desc=np.round(np.concatenate([f["desc"] for f in F]) * 255).astype(np.uint8), size=np.concatenate([f["size"] for f in F]))


def load_feats(path):
    z = np.load(path); o = np.r_[0, np.cumsum(z["n"])]
    D = z["desc"].astype(np.float32); D /= np.maximum(np.linalg.norm(D, axis=1, keepdims=True), 1e-6)      # 8-bit storage: back to unit length
    F = [dict(xy=z["xy"][a:b], X=z["X"][a:b], desc=D[a:b], size=z["size"][a:b]) for a, b in zip(o[:-1], o[1:])]
    return z["A"], F


# ───────────────────────── dense per-anchor data (point map + normals at half resolution)
class Dense:
    """per anchor: point map Xm (h2, w2, 3) and normal map Nm (camera frame, facing the camera) at step 2 of the 256x192 depth; valid mask"""
    def __init__(self, d, A, step=2, workers=3):
        self.K = d["K"]; w, h, fx, fy, cx, cy = self.K; self.step = step
        u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32)); self.rx, self.ry = (u - cx) / fx, (v - cy) / fy

        def one(k):
            z = s2c.depth(d, k); ok = (z > 0.3) & (z < 4.5); X = np.stack([self.rx * z, self.ry * z, z], -1)
            dx = np.zeros_like(X); dy = np.zeros_like(X); dx[:, 1:-1] = X[:, 2:] - X[:, :-2]; dy[1:-1] = X[2:] - X[:-2]
            n = np.cross(dx, dy); ln = np.linalg.norm(n, axis=-1); n /= np.maximum(ln, 1e-9)[..., None]
            n *= np.where((n * X).sum(-1) > 0, -1.0, 1.0)[..., None]
            okn = ok.copy(); okn[:, 1:-1] &= ok[:, 2:] & ok[:, :-2]; okn[1:-1] &= ok[2:] & ok[:-2]; okn[0] = okn[-1] = False; okn[:, 0] = okn[:, -1] = False
            jump = np.zeros_like(z); jump[:, 1:-1] = np.abs(z[:, 2:] - z[:, :-2]); jump[1:-1] = np.maximum(jump[1:-1], np.abs(z[2:] - z[:-2]))
            okn &= jump < 0.04 + 0.06 * z                                   # not on a depth edge
            okn &= (-(n * X).sum(-1) / np.maximum(np.linalg.norm(X, axis=-1), 1e-6)) > 0.17       # not seen at a grazing angle (> 80 deg)
            s = step
            return X[::s, ::s].astype(np.float32), n[::s, ::s].astype(np.float32), okn[::s, ::s]
        with ThreadPoolExecutor(workers) as ex: r = list(ex.map(one, [int(a) for a in A]))
        self.X = np.stack([a for a, _, _ in r]); self.N = np.stack([b for _, b, _ in r]); self.ok = np.stack([c for _, _, c in r])
        self.h2, self.w2 = self.ok.shape[1:]


# ───────────────────────── stage 3: candidate pairs
def candidates(d, A, P, dn, min_gap=20.0, min_overlap=0.25, max_angle=50.0, per_cluster=2, cluster_gap=4.0, sep=1.5, log=print):
    """pairs (a, b) of anchor indices, t[b] - t[a] > min_gap, whose poses say they look at the same surfaces.
    overlap = share of a's depth points (coarse grid) that fall inside b's frustum at a sensible range, both ways.
    For every a the later anchors are grouped into passes (time clusters) and the best `per_cluster` of each pass are kept."""
    t = d["t"][A]; n = len(A); w, h, fx, fy, cx, cy = d["K"]; PA = P[A]
    g = dn.X[:, 4::10, 4::10].reshape(n, -1, 3); gok = dn.ok[:, 4::10, 4::10].reshape(n, -1) | (g[..., 2] > 0.3)   # coarse points (any valid depth)
    gok = g[..., 2] > 0.3
    Wp = np.einsum("nij,nmj->nmi", PA[:, :3, :3], g) + PA[:, None, :3, 3]                       # world points per anchor
    Rw, tw = PA[:, :3, :3], PA[:, :3, 3]; fwd = Rw[:, :, 2]
    ov = np.zeros((n, n), np.float32)
    for a in range(n):
        m = gok[a]
        if m.sum() < 15: continue
        X = np.einsum("nji,mj->nmi", Rw, Wp[a][m]) - np.einsum("nji,nj->ni", Rw, tw)[:, None]      # a's points in every camera
        z = X[..., 2]; zz = np.maximum(z, 1e-3); u = X[..., 0] / zz * fx + cx; v = X[..., 1] / zz * fy + cy
        ins = (z > 0.25) & (z < 4.5) & (u > -0.1 * w) & (u < 1.1 * w) & (v > -0.1 * h) & (v < 1.1 * h)
        rr = z / np.maximum(g[a][m][None, :, 2], 1e-3); ins &= (rr > 0.4) & (rr < 2.5)        # scale change SIFT can stand
        ov[a] = ins.mean(1)
    ov = np.minimum(ov, ov.T); ang = np.degrees(np.arccos(np.clip(fwd @ fwd.T, -1, 1)))
    ok = (ov >= min_overlap) & (ang <= max_angle) & ((t[None, :] - t[:, None]) > min_gap)
    score = ov * np.cos(np.radians(ang)); pairs = []
    for a in range(n):
        js = np.nonzero(ok[a])[0]
        if not len(js): continue
        cl = np.r_[0, np.cumsum(np.diff(t[js]) > cluster_gap)]
        for c in range(cl[-1] + 1):
            jc = js[cl == c]; order = jc[np.argsort(-score[a, jc])]; chosen = []
            for j in order:
                if all(abs(t[j] - t[q]) >= sep for q in chosen): chosen.append(j)
                if per_cluster and len(chosen) >= per_cluster: break
            pairs += [(a, int(j)) for j in chosen]
    log(f"candidates: {int(ok.sum())} overlapping pairs (gap > {min_gap:.0f} s) -> {len(pairs)} kept ({per_cluster} per pass)")
    return np.array(pairs, int).reshape(-1, 2), ov


# ───────────────────────── stage 4: matching + 3D-3D RANSAC
def match_desc(da, db, ratio=0.8, Xa=None, Xb=None, Tp=None, gate=0.75):
    """ratio test + mutual nearest neighbour.  With a pose prior Tp (b -> a) only pairs whose 3D points land within `gate` m of each other
    compete (the drift is far below that), which rescues matches on repeated texture (tiles, identical chairs) from the ratio test"""
    if len(da) < 8 or len(db) < 8: return np.zeros((0, 2), int)
    S = da @ db.T
    if Tp is not None:
        Xp = Xb @ Tp[:3, :3].T + Tp[:3, 3]; D2 = ((Xa[:, None, :] - Xp[None, :, :]) ** 2).sum(-1); S = np.where(D2 < gate * gate, S, -1.0)
    ia = np.arange(len(da)); jb = np.argmax(S, 1); best = S[ia, jb]; S2 = S.copy(); S2[ia, jb] = -1; second = S2.max(1)
    d1 = np.sqrt(np.maximum(2 - 2 * best, 0)); d2 = np.sqrt(np.maximum(2 - 2 * second, 0))
    m = (best > 0) & (d1 < ratio * d2) & (np.argmax(S, 0)[jb] == ia)                            # ratio test + mutual nearest
    return np.stack([ia[m], jb[m]], 1)


def _batch_kabsch(P, Q):
    cp, cq = P.mean(1, keepdims=True), Q.mean(1, keepdims=True); H = np.einsum("hni,hnj->hij", P - cp, Q - cq)
    U, S, Vt = np.linalg.svd(H); V = np.swapaxes(Vt, 1, 2); Ut = np.swapaxes(U, 1, 2); dsg = np.sign(np.linalg.det(V @ Ut))
    D = np.tile(np.eye(3), (len(P), 1, 1)); D[:, 2, 2] = dsg; R = V @ D @ Ut
    return R, cq[:, 0] - np.einsum("hij,hj->hi", R, cp[:, 0])


def ransac_rigid(Xa, Xb, rng, iters=300, thr0=0.02, thr_z=0.015, min_inl=12):
    """rigid T with  T Xb ~ Xa  (b -> a).  inlier threshold grows with range (LiDAR depth + keypoint localisation error)"""
    m = len(Xa)
    if m < min_inl: return None
    thr = thr0 + thr_z * np.maximum(Xa[:, 2], Xb[:, 2])
    idx = np.stack([rng.permutation(m)[:3] for _ in range(iters)]) if m < 40 else rng.integers(0, m, (iters, 3))
    R, t = _batch_kabsch(Xb[idx], Xa[idx]); e = np.linalg.norm(np.einsum("hij,mj->hmi", R, Xb) + t[:, None] - Xa[None], axis=-1)
    cnt = (e < thr[None]).sum(1); b = int(np.argmax(cnt))
    if cnt[b] < min_inl: return None
    inl = e[b] < thr
    for _ in range(3):
        T = kabsch(Xb[inl], Xa[inl]); e1 = np.linalg.norm(Xb @ T[:3, :3].T + T[:3, 3] - Xa, axis=1); new = e1 < thr
        if new.sum() < min_inl: return None
        if (new == inl).all(): break
        inl = new
    return T, inl


def spread_ok(X, xy, min_sigma2=0.06, min_area=0.02):
    """inlier geometry check: 3D points must not be (nearly) collinear / bunched, and must cover some of the picture"""
    C = np.cov(X.T); ev = np.sort(np.linalg.eigvalsh(C))[::-1]; s2 = math.sqrt(max(ev[1], 0))
    hull = cv2.convexHull(xy.astype(np.float32)); area = cv2.contourArea(hull) / (IMG_W * IMG_H)
    return (s2 >= min_sigma2 and area >= min_area), s2, area


# ───────────────────────── stage 5: joint sparse + dense refinement, dense verification, information matrix
def refine_verify(dn, ia, ib, T, Fa=None, Fb=None, iters=6, sig_d=0.015, sig_f=0.03, cap_d=150, cap_f=60, src_step=2):
    """T: b -> a.  dense term: b's points projected into a's depth map (projective association), point-to-plane with a's normals.
    sparse term: feature inliers (Fa, Fb = matched 3D points in a / b), point-to-point.  returns dict(T, info 6x6 (b-frame perturbation
    of T, order v then w), stats)"""
    w, h, fx, fy, cx, cy = dn.K; s = dn.step
    okb = dn.ok[ib][::src_step, ::src_step]; pb = dn.X[ib][::src_step, ::src_step][okb].astype(np.float64); nb = dn.N[ib][::src_step, ::src_step][okb].astype(np.float64)
    Xa, Na, oka = dn.X[ia], dn.N[ia], dn.ok[ia]; za = Xa[..., 2]
    T = T.copy(); st = {}

    def assoc(T, tau):
        q = pb @ T[:3, :3].T + T[:3, 3]; z = q[:, 2]; zz = np.maximum(z, 1e-3)
        u = np.round((q[:, 0] / zz * fx + cx) / s).astype(int); v = np.round((q[:, 1] / zz * fy + cy) / s).astype(int)
        inb = (z > 0.25) & (u >= 0) & (u < dn.w2) & (v >= 0) & (v < dn.h2); idx = np.nonzero(inb)[0]
        zt = za[v[idx], u[idx]]; has = zt > 0.3; idx = idx[has]; zt = zt[has]; dz = q[idx, 2] - zt
        return q, idx, u[idx], v[idx], dz

    for it in range(iters):
        tau = 0.10 if it < 2 else (0.06 if it < 4 else 0.04)
        q, idx, u, v, dz = assoc(T, tau)
        near = (np.abs(dz) < tau) & oka[v, u]; i2 = idx[near]; qt = Xa[v[near], u[near]].astype(np.float64); nt = Na[v[near], u[near]].astype(np.float64)
        nsrc = nb[i2] @ T[:3, :3].T; near2 = (nsrc * nt).sum(1) > 0.6; i2, qt, nt = i2[near2], qt[near2], nt[near2]
        if len(i2) < 60 and Fa is None: return None
        r = ((q[i2] - qt) * nt).sum(1); npr = nt @ T[:3, :3]                                   # normal in b frame
        J = np.concatenate([npr, np.cross(pb[i2], npr)], 1)
        wd = np.where(np.abs(r) < 0.02, 1.0, 0.02 / np.maximum(np.abs(r), 1e-9)) * (min(1.0, cap_d / max(len(i2), 1)) / sig_d ** 2)
        H = (J * wd[:, None]).T @ J; g = (J * wd[:, None]).T @ r
        if Fa is not None and len(Fa):
            e = Fb @ T[:3, :3].T + T[:3, 3] - Fa; eb = e @ T[:3, :3]                             # residual in b frame
            wf = min(1.0, cap_f / len(Fa)) / sig_f ** 2
            Jf = np.concatenate([np.tile(np.eye(3), (len(Fb), 1, 1)), -skew(Fb)], 2)            # (n,3,6)
            H += wf * np.einsum("nij,nik->jk", Jf, Jf); g += wf * np.einsum("nij,ni->j", Jf, eb)
        try: dlt = -np.linalg.solve(H + 1e-6 * np.eye(6), g)
        except np.linalg.LinAlgError: return None
        T = se3_apply(T, dlt)
    # verification with the final T
    q, idx, u, v, dz = assoc(T, 0)
    tol = 0.03 + 0.01 * q[idx, 2]
    agree = np.abs(dz) < tol; through = dz < -(0.08 + 0.01 * q[idx, 2])                         # a saw through b's point = conflict
    n_agree, n_thr = int(agree.sum()), int(through.sum())
    st = dict(n_src=int(len(pb)), n_proj=int(len(idx)), n_agree=n_agree, n_through=n_thr, agree_frac=n_agree / max(n_agree + n_thr, 1),
              med_dz_cm=float(100 * np.median(np.abs(dz[agree]))) if n_agree else None, n_dense=int(len(i2)))
    if Fa is not None and len(Fa): st["feat_rms_cm"] = float(100 * np.sqrt(np.mean(np.sum((Fb @ T[:3, :3].T + T[:3, 3] - Fa) ** 2, 1))))
    return dict(T=T, info=H, st=st)


def loop_edges(d, A, F, dn, pairs, P, seed=0, min_inl=12, max_prior_t=1.0, max_prior_deg=15.0, min_agree=250, min_agree_frac=0.85,
               max_feat_rms=3.5, gate=0.75, workers=3, log=print):
    """run stages 4-5 on every candidate pair -> list of accepted edges dict(a, b (anchor idx), i, j (keyframe idx), T (j -> i), info, stats)
    and a counter of why pairs were rejected"""
    why = dict(few_matches=0, ransac=0, spread=0, prior=0, refine=0, dense=0, feat_rms=0, accepted=0); t0 = time.time()

    def one(n):
        a, b = pairs[n]; rng = np.random.default_rng([seed, n]); Tp = inv(P[A[a]]) @ P[A[b]]
        m = match_desc(F[a]["desc"], F[b]["desc"], Xa=F[a]["X"], Xb=F[b]["X"], Tp=Tp.astype(np.float32) if gate else None, gate=gate or 1.0)
        if len(m) < min_inl: return "few_matches"
        Xa, Xb = F[a]["X"][m[:, 0]].astype(np.float64), F[b]["X"][m[:, 1]].astype(np.float64)
        r = ransac_rigid(Xa, Xb, rng, min_inl=min_inl)
        if r is None: return "ransac"
        T, inl = r
        ok, s2, area = spread_ok(Xa[inl], F[a]["xy"][m[inl, 0]]); ok2, s2b, areab = spread_ok(Xb[inl], F[b]["xy"][m[inl, 1]])
        if not (ok and ok2): return "spread"
        c = Xb[inl].mean(0)
        dpos = float(np.linalg.norm(T[:3, :3] @ c + T[:3, 3] - (Tp[:3, :3] @ c + Tp[:3, 3]))); dang = float(rot_deg(T[:3, :3].T @ Tp[:3, :3]))
        if dpos > max_prior_t or dang > max_prior_deg: return "prior"
        rv = refine_verify(dn, a, b, T, Xa[inl], Xb[inl])
        if rv is None: return "refine"
        st = rv["st"]
        if st["n_agree"] < min_agree or st["agree_frac"] < min_agree_frac: return "dense"
        if st["feat_rms_cm"] > max_feat_rms: return "feat_rms"
        st.update(matches=int(len(m)), inliers=int(inl.sum()), sigma2=round(s2, 3), area=round(float(min(area, areab)), 3), prior_dpos_cm=round(100 * dpos, 1), prior_ddeg=round(dang, 2),
                  centroid_z=float(c[2]), refine_shift_cm=round(100 * float(np.linalg.norm(rv["T"][:3, :3] @ c + rv["T"][:3, 3] - (T[:3, :3] @ c + T[:3, 3]))), 2))
        return dict(a=int(a), b=int(b), i=int(A[a]), j=int(A[b]), T=rv["T"], T_feat=T, info=rv["info"], st=st, m=m[inl])
    with ThreadPoolExecutor(workers) as ex: R = list(ex.map(one, range(len(pairs))))
    out = []
    for r in R:
        if isinstance(r, str): why[r] += 1
        else: why["accepted"] += 1; out.append(r)
    log(f"loop edges: {len(pairs)} candidate pairs -> {len(out)} accepted  {why}  {time.time() - t0:.0f}s")
    return out, why


# ───────────────────────── jumps in the ARKit track
def jump_edges(d, k_acc=0.006):
    """consecutive-keyframe steps that contain an implausible 60 Hz pose step: the second difference of the ARKit position
    (acceleration * dt^2) is far above what a hand can do -> list of keyframe indices k (edge k -> k+1) and the size (m)"""
    od = d["odometry"]; p = od[:, 2:5]; acc = np.zeros(len(p)); acc[1:-1] = np.linalg.norm(p[2:] - 2 * p[1:-1] + p[:-2], axis=1)
    dt = np.median(np.diff(od[:, 0])); thr = k_acc * (dt / (1 / 60.0)) ** 2                    # 6 mm per (1/60 s)^2  = 21 m/s^2
    row = d["row"]; out = []
    for k in range(len(row) - 1):
        a = acc[row[k]:row[k + 1] + 1]
        if len(a) and a.max() > thr: out.append((k, float(a.max())))
    return out


# ───────────────────────── stage 6: pose graph
def _edge_res(Ti, Tj, Z):
    """e = pseudo-log(Z^-1 Ti^-1 Tj) (v, w);  Jacobians wrt right perturbations of Ti, Tj"""
    M = inv(Ti) @ Tj; E = inv(Z) @ M; e = np.concatenate([E[..., :3, 3], so3_log(E[..., :3, :3])], -1)
    Mi = inv(M); R, t = Mi[..., :3, :3], Mi[..., :3, 3]; RE = E[..., :3, :3]
    Ad = np.zeros(E.shape[:-2] + (6, 6)); Ad[..., :3, :3] = R; Ad[..., 3:, 3:] = R; Ad[..., :3, 3:] = skew(t) @ R
    Jj = np.zeros_like(Ad); Jj[..., :3, :3] = RE; Jj[..., 3:, 3:] = np.eye(3)
    Ji = -Jj @ Ad
    return e, Ji, Jj


def optimise(P0, odo, loops, tilt_ref=None, pos_ref=None, sig_tilt_deg=0.3, sig_anchor_t=1.0, huber_anchor=2.0, sig_anchor_yaw_deg=20.0, mu_sched=(400.0, 100.0, 25.0), iters_per=4,
             prune_w=0.25, log=print):
    """P0: initial poses (N,4,4).  odo / loops: dict(i, j (int arrays), Z (E,4,4) = pose of j in i, L (E,6,6) sqrt-information (upper: e -> L e)).
    Loop edges get the line-process weight  w = (mu / (mu + chi2))^2  (Geman-McClure; mu lowered in stages), edges with w < prune_w are
    dropped for the final solve.  tilt prior: rotation about the two horizontal world axes relative to tilt_ref (ARKit gravity), weak position /
    yaw prior to P0 for the gauge.  -> P (N,4,4), dict(weights, chi2, pruned)"""
    N = len(P0); P = P0.copy(); Rref = (tilt_ref if tilt_ref is not None else P0)[:, :3, :3].copy(); t_ref = (pos_ref if pos_ref is not None else P0)[:, :3, 3].copy()
    nl = len(loops["i"]); w_loop = np.ones(nl); keep = np.ones(nl, bool)
    s_tilt = 1.0 / np.radians(sig_tilt_deg); s_yaw = 1.0 / np.radians(sig_anchor_yaw_deg); s_t = 1.0 / sig_anchor_t
    ar = np.arange(6)

    def solve(P, w_loop, keep):
        rows, cols, vals, res = [], [], [], []; off = 0
        for E, wts in ((odo, None), (loops, w_loop)):
            ii, jj = E["i"], E["j"]
            if wts is not None: ii, jj = ii[keep], jj[keep]
            if not len(ii): continue
            Z = E["Z"] if wts is None else E["Z"][keep]; L = E["L"] if wts is None else E["L"][keep]
            e, Ji, Jj = _edge_res(P[ii], P[jj], Z)
            if wts is not None: L = L * np.sqrt(wts[keep])[:, None, None]
            r = np.einsum("eab,eb->ea", L, e); Ai = L @ Ji; Aj = L @ Jj; ne = len(ii)
            rr = (off + 6 * np.arange(ne)[:, None, None] + ar[None, :, None]) * np.ones((1, 1, 6), int)
            for A_, idx in ((Ai, ii), (Aj, jj)):
                cc = (6 * idx[:, None, None] + ar[None, None, :]) * np.ones((1, 6, 1), int)
                rows.append(rr.ravel()); cols.append(cc.ravel()); vals.append(A_.ravel())
            res.append(r.ravel()); off += 6 * ne
        # priors: world-frame rotation offset from the reference (tilt strong, yaw weak) and position
        dR = P[:, :3, :3] @ np.swapaxes(Rref, 1, 2); wv = so3_log(dR); sc = np.array([s_tilt, s_tilt, s_yaw])
        r = wv * sc; Jr = P[:, :3, :3] * sc[None, :, None]                                     # d(world rot)/d(local w) = R
        rr = (off + 3 * np.arange(N)[:, None, None] + np.arange(3)[None, :, None]) * np.ones((1, 1, 3), int); cc = (6 * np.arange(N)[:, None, None] + 3 + np.arange(3)[None, None, :]) * np.ones((1, 3, 1), int)
        rows.append(rr.ravel()); cols.append(cc.ravel()); vals.append(Jr.ravel()); res.append(r.ravel()); off += 3 * N
        r = (P[:, :3, 3] - t_ref) * s_t; wa = np.sqrt(np.minimum(1.0, huber_anchor / np.maximum(np.linalg.norm(r, axis=1), 1e-9)))   # Huber (IRLS)
        r = r * wa[:, None]; Jt = P[:, :3, :3] * (s_t * wa)[:, None, None]
        rr = (off + 3 * np.arange(N)[:, None, None] + np.arange(3)[None, :, None]) * np.ones((1, 1, 3), int); cc = (6 * np.arange(N)[:, None, None] + np.arange(3)[None, None, :]) * np.ones((1, 3, 1), int)
        rows.append(rr.ravel()); cols.append(cc.ravel()); vals.append(Jt.ravel()); res.append(r.ravel()); off += 3 * N
        J = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(off, 6 * N)); r = np.concatenate(res)
        H = (J.T @ J).tocsc(); g = J.T @ r
        dx = spl.spsolve(H + 1e-9 * sp.identity(6 * N, format="csc"), -g)
        return se3_apply(P, dx.reshape(N, 6)), float(r @ r), float(np.abs(dx).max())

    def chi2(P):
        if not nl: return np.zeros(0)
        e, _, _ = _edge_res(P[loops["i"]], P[loops["j"]], loops["Z"]); r = np.einsum("eab,eb->ea", loops["L"], e); return (r ** 2).sum(1)

    hist = []
    for mu in mu_sched:
        for it in range(iters_per):
            c = chi2(P); w_loop = (mu / (mu + c)) ** 2 if nl else w_loop
            P, cost, step = solve(P, w_loop, keep); hist.append((mu, round(cost, 1), round(step, 5)))
            if step < 1e-4: break
    c = chi2(P); w_loop = (mu_sched[-1] / (mu_sched[-1] + c)) ** 2 if nl else w_loop; keep = w_loop >= prune_w
    for it in range(4):                                                                         # final solve without the pruned edges
        c = chi2(P); w2 = (mu_sched[-1] / (mu_sched[-1] + c)) ** 2 if nl else w_loop
        P, cost, step = solve(P, w2, keep); hist.append(("final", round(cost, 1), round(step, 5)))
        if step < 1e-4: break
    c = chi2(P)
    return P, dict(weights=w_loop, chi2=c, keep=keep, pruned=int((~keep).sum()), hist=hist)


def make_odo(P_src, t, jumps=(), sig_t=0.002, sig_t_rel=0.01, sig_r_deg=0.03, jump_scale=50.0, gap_ref=None):
    """odometry edges between consecutive keyframes from the ARKit relative pose.  sigma grows with sqrt(dt / median dt) (random walk),
    and by jump_scale on steps flagged as ARKit jumps"""
    N = len(P_src); i = np.arange(N - 1); j = i + 1; Z = inv(P_src[i]) @ P_src[j]
    dt = np.diff(t); ref = gap_ref or float(np.median(dt)); k = np.sqrt(np.maximum(dt / ref, 1.0)); dist = np.linalg.norm(Z[:, :3, 3], axis=1)
    st = (sig_t + sig_t_rel * dist) * k; sr = np.radians(sig_r_deg) * k
    for kk, _ in jumps: st[kk] *= jump_scale; sr[kk] *= jump_scale
    L = np.zeros((N - 1, 6, 6)); L[:, [0, 1, 2], [0, 1, 2]] = (1 / st)[:, None]; L[:, [3, 4, 5], [3, 4, 5]] = (1 / sr)[:, None]
    return dict(i=i, j=j, Z=Z, L=L)


def make_loops(edges, info_scale=1.0, max_sigma_floor=0.0):
    """loop edges -> arrays; L = Cholesky factor (upper) of the 6x6 information"""
    if not edges: return dict(i=np.zeros(0, int), j=np.zeros(0, int), Z=np.zeros((0, 4, 4)), L=np.zeros((0, 6, 6)))
    L = []
    for e in edges:
        H = e["info"] * info_scale; H = 0.5 * (H + H.T) + 1e-6 * np.eye(6); L.append(np.linalg.cholesky(H).T)
    return dict(i=np.array([e["i"] for e in edges]), j=np.array([e["j"] for e in edges]), Z=np.array([e["T"] for e in edges]), L=np.array(L))


# ───────────────────────── dense term (BundleFusion's dense part): joint point-to-plane over many anchor pairs
def overlap_matrix(d, A, P, dn):
    """ov[a, b] = share of a's coarse depth points that fall inside b's frustum (0.25-4.5 m); symmetric min"""
    n = len(A); w, h, fx, fy, cx, cy = d["K"]; PA = P[A]
    g = dn.X[:, 4::10, 4::10].reshape(n, -1, 3); gok = g[..., 2] > 0.3
    Wp = np.einsum("nij,nmj->nmi", PA[:, :3, :3], g) + PA[:, None, :3, 3]; Rw, tw = PA[:, :3, :3], PA[:, :3, 3]; ov = np.zeros((n, n), np.float32)
    Rt = np.einsum("nji,nj->ni", Rw, tw)
    for a in range(n):
        m = gok[a]
        if m.sum() < 15: continue
        X = np.einsum("nji,mj->nmi", Rw, Wp[a][m]) - Rt[:, None]; z = X[..., 2]; zz = np.maximum(z, 1e-3)
        u = X[..., 0] / zz * fx + cx; v = X[..., 1] / zz * fy + cy
        ov[a] = ((z > 0.25) & (z < 4.5) & (u > 0) & (u < w) & (v > 0) & (v < h)).mean(1)
    return np.minimum(ov, ov.T)


def dense_pairs(d, A, P, dn, min_gap=3.0, min_overlap=0.2, per_anchor=12, cluster_gap=4.0, ov=None):
    """for every anchor: the best-overlapping partner in each other pass (time cluster), up to per_anchor passes -> unique pairs (a < b)"""
    t = d["t"][A]; n = len(A); ov = overlap_matrix(d, A, P, dn) if ov is None else ov
    ok = (ov >= min_overlap) & (np.abs(t[None, :] - t[:, None]) > min_gap); S = set()
    for a in range(n):
        js = np.nonzero(ok[a])[0]
        if not len(js): continue
        cl = np.r_[0, np.cumsum(np.diff(t[js]) > cluster_gap)]; best = []
        for c in range(cl[-1] + 1):
            jc = js[cl == c]; j = jc[np.argmax(ov[a, jc])]; best.append((ov[a, j], j))
        for _, j in sorted(best, reverse=True)[:per_anchor]: S.add((min(a, int(j)), max(a, int(j))))
    return np.array(sorted(S), int).reshape(-1, 2), ov


def dense_term(dn, ia, ib, T, tau=0.08, sig_d=0.015, cap_d=150, src_step=2, huber=0.02):
    """one linearisation of the point-to-plane cost of b's points against a's depth map at relative pose T (b -> a).
    -> H (6x6), g (6), stats; perturbation = right-multiplied on T (b frame), order (v, w).  None if too few associations"""
    w, h, fx, fy, cx, cy = dn.K; s = dn.step
    okb = dn.ok[ib][::src_step, ::src_step]; pb = dn.X[ib][::src_step, ::src_step][okb].astype(np.float64); nb = dn.N[ib][::src_step, ::src_step][okb].astype(np.float64)
    if len(pb) < 100: return None
    R, t = T[:3, :3], T[:3, 3]; q = pb @ R.T + t; z = q[:, 2]; zz = np.maximum(z, 1e-3)
    u = np.round((q[:, 0] / zz * fx + cx) / s).astype(int); v = np.round((q[:, 1] / zz * fy + cy) / s).astype(int)
    idx = np.nonzero((z > 0.25) & (u >= 0) & (u < dn.w2) & (v >= 0) & (v < dn.h2))[0]
    if len(idx) < 100: return None
    u, v = u[idx], v[idx]; Xa = dn.X[ia][v, u]; zt = Xa[:, 2]; has = zt > 0.3; dz = q[idx, 2] - zt
    tol = 0.03 + 0.01 * zt; n_agree = int((has & (np.abs(dz) < tol)).sum()); n_thr = int((has & (dz < -(0.08 + 0.01 * zt))).sum())
    near = has & (np.abs(dz) < tau) & dn.ok[ia][v, u]; i2 = idx[near]; qt = Xa[near].astype(np.float64); nt = dn.N[ia][v[near], u[near]].astype(np.float64)
    keep = ((nb[i2] @ R.T) * nt).sum(1) > 0.5; i2, qt, nt = i2[keep], qt[keep], nt[keep]
    if len(i2) < 100: return None
    r = ((q[i2] - qt) * nt).sum(1); npr = nt @ R; J = np.concatenate([npr, np.cross(pb[i2], npr)], 1)
    wd = np.where(np.abs(r) < huber, 1.0, huber / np.maximum(np.abs(r), 1e-9)) * (min(1.0, cap_d / len(i2)) / sig_d ** 2)
    H = (J * wd[:, None]).T @ J; g = (J * wd[:, None]).T @ r
    return H, g, dict(n=int(len(i2)), n_agree=n_agree, n_through=n_thr, agree_frac=n_agree / max(n_agree + n_thr, 1), med_r_cm=float(100 * np.median(np.abs(r))), n_has=int(has.sum()))


def dense_edges(dn, A, pairs, P, tau=0.08, min_frac=0.5, scale=1.0, eps_rel=1e-4, workers=3):
    """linearised dense terms for all pairs at the current poses -> edge arrays (i, j, Z, L, c) with residual  L e - c,
    e = log(Z^-1 Ti^-1 Tj); Z = the current relative pose, c = L e*, e* = -(H + eps)^-1 g  (the minimiser of the pair's quadratic)"""
    PA = P[A]

    def one(p):
        a, b = p; T = inv(PA[a]) @ PA[b]; r = dense_term(dn, a, b, T, tau=tau)
        if r is None: return None
        H, g, st = r
        if st["agree_frac"] < min_frac: return None
        H = H * scale; g = g * scale; Hr = H + (eps_rel * np.trace(H) / 6 + 1e-9) * np.eye(6); L = np.linalg.cholesky(Hr).T; es = -np.linalg.solve(Hr, g)
        return a, b, T, L, L @ es, st
    with ThreadPoolExecutor(workers) as ex: R = [r for r in ex.map(one, [tuple(p) for p in pairs]) if r is not None]
    if not R: return None, []
    return dict(i=A[np.array([r[0] for r in R])], j=A[np.array([r[1] for r in R])], Z=np.array([r[2] for r in R]), L=np.array([r[3] for r in R]), c=np.array([r[4] for r in R])), [r[5] for r in R]


def gn(P0, sets, tilt_ref, pos_ref, sig_tilt_deg=0.3, sig_anchor_t=1.0, huber_anchor=2.0, sig_anchor_yaw_deg=20.0, iters=3):
    """plain Gauss-Newton over edge sets [dict(i, j, Z, L, c (optional offset), w (optional per-edge weight))] + the priors of optimise()"""
    N = len(P0); P = P0.copy(); Rref = tilt_ref[:, :3, :3]; t_ref = pos_ref[:, :3, 3]; ar = np.arange(6)
    sc = np.array([1 / np.radians(sig_tilt_deg)] * 2 + [1 / np.radians(sig_anchor_yaw_deg)]); s_t = 1.0 / sig_anchor_t
    for it in range(iters):
        rows, cols, vals, res = [], [], [], []; off = 0
        for E in sets:
            if E is None or not len(E["i"]): continue
            ii, jj = E["i"], E["j"]; e, Ji, Jj = _edge_res(P[ii], P[jj], E["Z"]); L = E["L"]
            r = np.einsum("eab,eb->ea", L, e)
            if E.get("c") is not None: r = r - E["c"]
            Ai, Aj = L @ Ji, L @ Jj
            if E.get("w") is not None:
                sw = np.sqrt(E["w"]); r = r * sw[:, None]; Ai = Ai * sw[:, None, None]; Aj = Aj * sw[:, None, None]
            ne = len(ii); rr = (off + 6 * np.arange(ne)[:, None, None] + ar[None, :, None]) * np.ones((1, 1, 6), int)
            for A_, idx in ((Ai, ii), (Aj, jj)):
                cc = (6 * idx[:, None, None] + ar[None, None, :]) * np.ones((1, 6, 1), int); rows.append(rr.ravel()); cols.append(cc.ravel()); vals.append(A_.ravel())
            res.append(r.ravel()); off += 6 * ne
        wv = so3_log(P[:, :3, :3] @ np.swapaxes(Rref, 1, 2)); r = wv * sc; Jr = P[:, :3, :3] * sc[None, :, None]
        rr = (off + 3 * np.arange(N)[:, None, None] + np.arange(3)[None, :, None]) * np.ones((1, 1, 3), int); cc = (6 * np.arange(N)[:, None, None] + 3 + np.arange(3)[None, None, :]) * np.ones((1, 3, 1), int)
        rows.append(rr.ravel()); cols.append(cc.ravel()); vals.append(Jr.ravel()); res.append(r.ravel()); off += 3 * N
        r = (P[:, :3, 3] - t_ref) * s_t; wa = np.sqrt(np.minimum(1.0, huber_anchor / np.maximum(np.linalg.norm(r, axis=1), 1e-9))); r = r * wa[:, None]; Jt = P[:, :3, :3] * (s_t * wa)[:, None, None]
        rr = (off + 3 * np.arange(N)[:, None, None] + np.arange(3)[None, :, None]) * np.ones((1, 1, 3), int); cc = (6 * np.arange(N)[:, None, None] + np.arange(3)[None, None, :]) * np.ones((1, 3, 1), int)
        rows.append(rr.ravel()); cols.append(cc.ravel()); vals.append(Jt.ravel()); res.append(r.ravel()); off += 3 * N
        J = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(off, 6 * N)); r = np.concatenate(res)
        dx = spl.spsolve((J.T @ J).tocsc() + 1e-9 * sp.identity(6 * N, format="csc"), -(J.T @ r)); P = se3_apply(P, dx.reshape(N, 6))
        if np.abs(dx).max() < 1e-4: break
    return P
