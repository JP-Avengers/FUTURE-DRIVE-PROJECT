"""시험: 물체를 가장 잘 본 '한 번 지나간 구간'만으로 그 자리를 다시 합치면 가는 것(다리)이 살아나나. 재기만 함.
세 자리(의자 다리 · 칠판 다리 · 바닥의 본체), 반경 0.6 m · 높이 0.04 ~ 1.3 m.
A = 그 자리를 본 모든 키프레임 · B2/B1 = 가장 잘 본 한 번(30초까지)의 짝수 번째 장만, 칸 2 cm / 1 cm · C = 가장 잘 본 두 번.
재는 장: 가장 잘 본 한 번의 홀수 번째 장(B 를 만드는 데 안 쓴 것).  python seg.py <작업(바로잡은 자세)> <출력> [--site=이름:x,y ...]"""
import sys, os, json, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, open3d as o3d, s2c
job, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True); d = s2c.load(job); ov = os.path.join(job, "poses_override.npy")
P = np.load(ov) if os.path.exists(ov) else d["P_fix"]; T = d["T_scene"]; PS = np.einsum("ij,njk->nik", T, P); t = d["t"]; N = len(t); w, h, fx, fy, cx, cy = d["K"]
R, Z0, Z1 = 0.6, 0.04, 1.3; u, v = np.meshgrid(np.arange(0, w, 2), np.arange(0, h, 2)); u, v = u.ravel(), v.ravel()
def pts(k, uu=u, vv=v, D=None):
    D = s2c.depth(d, k) if D is None else D; z = D[vv, uu]; m = z > 0.2; z = z[m]
    return np.stack([(uu[m] - cx) / fx * z, (vv[m] - cy) / fy * z, z], 1) @ PS[k][:3, :3].T + PS[k][:3, 3], m
def seen_point(k, fu, fv):
    D = s2c.depth(d, k); uu, vv = int(fu * w), int(fv * h)
    for r in range(0, 30):
        win = D[max(0, vv - r):vv + r + 1, max(0, uu - r):uu + r + 1]
        if (win > 0.2).any():
            jj, ii = np.nonzero(win > 0.2); j, i = jj[0] + max(0, vv - r), ii[0] + max(0, uu - r); z = D[j, i]
            return np.array([(i - cx) / fx * z, (j - cy) / fy * z, z]) @ PS[k][:3, :3].T + PS[k][:3, 3]
SITES = {"chair_legs": seen_point(90, 0.5, 0.5)[:2], "board_legs": np.array([2.94, -2.30]), "pc_case": seen_point(1696, 0.67, 0.50)[:2]}
custom = [a_[7:] for a_ in sys.argv if a_.startswith("--site=")]                # --site=이름:x,y 를 주면 그 자리들만 (여러 번 줄 수 있음)
if custom: SITES = {c_.split(":")[0]: np.array([float(x_) for x_ in c_.split(":")[1].split(",")]) for c_ in custom}
cnt = {s: np.zeros(N, np.int32) for s in SITES}; t0 = time.time()
for k in range(N):
    X, _ = pts(k)
    for s, c0 in SITES.items(): cnt[s][k] = int(((np.linalg.norm(X[:, :2] - c0, axis=1) < R) & (X[:, 2] > Z0) & (X[:, 2] < Z1)).sum())
intr = o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)
def fuse(ks, voxel):
    vol = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=voxel, sdf_trunc=4 * voxel, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
    for k in ks:
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(np.ascontiguousarray(s2c.color_small(d, k))), o3d.geometry.Image(cv2.imread(d["fr"]["depth"][k], cv2.IMREAD_UNCHANGED)), depth_scale=1000.0, depth_trunc=5.0, convert_rgb_to_intensity=False)
        vol.integrate(rgbd, intr, np.linalg.inv(PS[k]))
    return vol.extract_triangle_mesh()
def crop(m, c0):
    V = np.asarray(m.vertices); keep = (np.linalg.norm(V[:, :2] - c0, axis=1) < R) & (V[:, 2] > Z0) & (V[:, 2] < Z1); F = np.asarray(m.triangles); kf = keep[F].all(1)
    mm = o3d.geometry.TriangleMesh(m); mm.remove_triangles_by_mask(~kf); mm.remove_unreferenced_vertices(); return mm
def dist(m, X):
    if len(np.asarray(m.triangles)) == 0 or len(X) == 0: return np.full(len(X), 9.0)
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m)); return sc.compute_distance(o3d.core.Tensor(X.astype(np.float32))).numpy()
def thin_mask(D):
    """가는 것: 가로줄에서 폭 8화소 아래의 앞쪽 띠이고 양옆이 10 cm 넘게 뒤(배경)인 깊이 화소"""
    out = np.zeros(D.shape, bool)
    for j in range(D.shape[0]):
        row = D[j]; i = 0
        while i < w:
            if row[i] <= 0.2: i += 1; continue
            e = i
            while e + 1 < w and row[e + 1] > 0.2 and abs(row[e + 1] - row[e]) < 0.05: e += 1
            if e - i + 1 < 8 and i > 0 and e < w - 1:
                l = row[max(0, i - 4):i]; r = row[e + 1:e + 5]; l = l[l > 0.2]; r = r[r > 0.2]; z = row[i:e + 1].mean()
                if len(l) and len(r) and l.min() > z + 0.10 and r.min() > z + 0.10: out[j, i:e + 1] = True
            i = e + 1
    return out
res = {}
for s, c0 in SITES.items():
    n = cnt[s]; on = n >= 150; runs = []; k = 0
    while k < N:
        if on[k]:
            e = k
            while e + 1 < N and (on[e + 1] or (t[min(e + 2, N - 1)] - t[e] < 5.0 and on[min(e + 2, N - 1)])): e += 1
            runs.append((int(n[k:e + 1].sum()), k, e)); k = e + 1
        else: k += 1
    runs.sort(reverse=True)
    if not runs: res[s] = dict(error="본 프레임이 없음"); continue
    def window(k0, k1):                                          # 30초 안에서 가장 많이 본 구간
        best = (0, k0, k1)
        for a in range(k0, k1 + 1):
            b = a
            while b + 1 <= k1 and t[b + 1] - t[a] <= 30.0: b += 1
            sc_ = int(n[a:b + 1].sum())
            if sc_ > best[0]: best = (sc_, a, b)
        return best[1], best[2]
    a1, b1 = window(runs[0][1], runs[0][2]); best = [k for k in range(a1, b1 + 1) if on[k]]; fuse_b = best[0::2]; ev = best[1::2]
    allk = [k for k in range(N) if on[k] and k not in set(ev)]; two = list(fuse_b)
    if len(runs) > 1: a2, b2 = window(runs[1][1], runs[1][2]); two += [k for k in range(a2, b2 + 1) if on[k]]
    Xall, Xthin = [], []
    for k in ev:
        D = s2c.depth(d, k); uu, vv = np.meshgrid(np.arange(w), np.arange(h)); uu, vv = uu.ravel(), vv.ravel(); X, m = pts(k, uu, vv, D); th = thin_mask(D).ravel()[m]
        ins = (np.linalg.norm(X[:, :2] - c0, axis=1) < R) & (X[:, 2] > Z0) & (X[:, 2] < Z1); Xall.append(X[ins]); Xthin.append(X[ins & th])
    Xall, Xthin = np.vstack(Xall), np.vstack(Xthin); M = {}
    for name, ks, vox in (("A", allk, 0.02), ("B2", fuse_b, 0.02), ("B1", fuse_b, 0.01), ("C", two, 0.02)):
        full = fuse(ks, vox); m = crop(full, c0); M[name] = m; o3d.io.write_triangle_mesh(os.path.join(out, f"{s}_{name}.ply"), full)
    VA = np.asarray(M["A"].vertices); row = {}
    for name, m in M.items():
        V = np.asarray(m.vertices); dv = dist(m, Xall); dt = dist(m, Xthin)
        from scipy.spatial import cKDTree
        sup = cKDTree(Xall).query(V, distance_upper_bound=0.03)[0] if len(V) and len(Xall) else np.array([])
        ids, c_, ar_ = m.cluster_connected_triangles() if len(np.asarray(m.triangles)) else ([], [], []); c_, ar_ = np.asarray(c_), np.asarray(ar_)
        row[name] = dict(thin_recall=round(float((dt < 0.03).mean()), 3) if len(dt) else None, surface_recall=round(float((dv < 0.03).mean()), 3), unsupported=round(float(np.isinf(sup).mean()), 3) if len(sup) else None,
                         covers_A=round(float((dist(m, VA) < 0.03).mean()), 3) if len(VA) else None, debris_pct=round(100 * float(ar_[c_ < 200].sum() / max(ar_.sum(), 1e-9)), 2) if len(ar_) else None, tris=int(len(np.asarray(m.triangles))))
    a, b = row["A"], row["B2"]; gain = (b["thin_recall"] or 0) - (a["thin_recall"] or 0)
    verdict = "합격" if gain > 0.20 and (b["covers_A"] or 0) > 0.70 and (b["debris_pct"] or 0) - (a["debris_pct"] or 0) <= 2.0 else ("버림" if gain < 0.10 else "애매")
    res[s] = dict(center=np.round(c0, 2).tolist(), passes=len(runs), best_pass_s=round(float(t[b1] - t[a1]), 1), frames=dict(A=len(allk), B=len(fuse_b), C=len(two), eval=len(ev)), thin_points=int(len(Xthin)), all_points=int(len(Xall)), rows=row, thin_gain_B2=round(gain, 3), verdict=verdict, eval_kf=int(ev[len(ev) // 2]))
    print(s, json.dumps(res[s], ensure_ascii=False), flush=True)
json.dump(res, open(os.path.join(out, "seg.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); print("초", round(time.time() - t0))
