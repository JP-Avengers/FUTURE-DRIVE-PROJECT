"""Refine a loop transform T (j-cam -> i-cam) with sparse (feature reprojection, both directions) + dense (projective point-to-plane on the
depth maps, both directions) terms, BundleFusion-style, and return its 6x6 information matrix (so the pose graph knows which directions are
well constrained - a 3D-3D fit pins the transform at the matched points, not at the camera)."""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

def skew(v):
    S = np.zeros(v.shape[:-1] + (3, 3)); S[..., 0, 1] = -v[..., 2]; S[..., 0, 2] = v[..., 1]; S[..., 1, 0] = v[..., 2]; S[..., 1, 2] = -v[..., 0]; S[..., 2, 0] = -v[..., 1]; S[..., 2, 1] = v[..., 0]; return S

def points_normals(D, K):
    """-> X (h,w,3), n (h,w,3; towards camera), valid (h,w)"""
    w, h, fx, fy, cx, cy = K; u, v = np.meshgrid(np.arange(w), np.arange(h)); X = np.stack([(u - cx) / fx * D, (v - cy) / fy * D, D], -1)
    val = D > 0.25; dx = np.zeros_like(X); dy = np.zeros_like(X); dx[:, 1:-1] = X[:, 2:] - X[:, :-2]; dy[1:-1] = X[2:] - X[:-2]
    ok = val.copy(); ok[:, 1:-1] &= val[:, 2:] & val[:, :-2]; ok[1:-1] &= val[2:] & val[:-2]; ok[0] = ok[-1] = False; ok[:, 0] = ok[:, -1] = False
    ok &= (np.abs(dx[..., 2]) < 0.04 + 0.06 * D) & (np.abs(dy[..., 2]) < 0.04 + 0.06 * D)          # no depth edges, no extreme grazing
    n = np.cross(dx, dy); ln = np.linalg.norm(n, axis=-1); ok &= ln > 1e-9; n = n / np.maximum(ln, 1e-9)[..., None]
    flip = (n * X).sum(-1) > 0; n[flip] *= -1; return X.astype(np.float32), n.astype(np.float32), ok

def _dense(T, Xs, Xt, nt, okt, K, near):
    """source points Xs (n,3 in source cam), T: source cam -> target cam. -> r (m), J wrt point motion in target frame rows = n^T, mask indices"""
    w, h, fx, fy, cx, cy = K; p = Xs @ T[:3, :3].T + T[:3, 3]; z = p[:, 2]; m = z > 0.25
    uu = np.round(p[:, 0] / np.maximum(z, 1e-3) * fx + cx).astype(int); vv = np.round(p[:, 1] / np.maximum(z, 1e-3) * fy + cy).astype(int)
    m &= (uu >= 1) & (uu < w - 1) & (vv >= 1) & (vv < h - 1); idx = np.nonzero(m)[0]; uu, vv = uu[idx], vv[idx]
    g = okt[vv, uu]; idx, uu, vv = idx[g], uu[g], vv[g]; q = Xt[vv, uu]; n = nt[vv, uu]; r = ((p[idx] - q) * n).sum(1)
    g = (np.abs(r) < near) & (np.abs(p[idx, 2] - q[:, 2]) < 2.5 * near); return r[g], n[g], idx[g], p[idx][g]

def refine(T0, fi, fj, Ki, Kj, Di, Dj, K, iters=8, s_px=2.0, s_d=0.01, n_eff=300.0, near=0.06, step=4, near0=None, use_dense=True, use_feat=True, max_move=(0.08, 4.0)):
    """fi/fj: dict(xy (n,2 px at 960x720), X (n,3 cam)) of the inlier matches in the same order. Ki/Kj: (fx,fy,cx,cy) at 960x720 per frame.
    Di/Dj depth maps, K depth intrinsics (constant, as the fusion uses). -> T, info(6x6, perturbation (v,w) on the right of T), stats"""
    T = T0.copy(); Xi_map, ni_map, oki = points_normals(Di, K); Xj_map, nj_map, okj = points_normals(Dj, K)
    gi = np.zeros_like(oki); gi[step // 2::step, step // 2::step] = True; gj = gi.copy(); Si = Xi_map[oki & gi & (Di < 4.0)]; Sj = Xj_map[okj & gj & (Dj < 4.0)]
    st = dict(); H = np.eye(6) * 1e-9
    near_end = near
    for it in range(iters + 1):
        near = near_end if (near0 is None or it >= iters // 2) else near0
        Rm, tv = T[:3, :3], T[:3, 3]; rows, res, wts = [], [], []
        if use_feat and len(fi["X"]) >= 4:
            # j -> i : p = T Xj, observed in image i
            p = fj["X"] @ Rm.T + tv; z = np.maximum(p[:, 2], 0.1); fx, fy, cx, cy = Ki
            e = np.stack([p[:, 0] / z * fx + cx - fi["xy"][:, 0], p[:, 1] / z * fy + cy - fi["xy"][:, 1]], 1)
            Jp = np.zeros((len(p), 2, 3)); Jp[:, 0, 0] = fx / z; Jp[:, 0, 2] = -fx * p[:, 0] / z ** 2; Jp[:, 1, 1] = fy / z; Jp[:, 1, 2] = -fy * p[:, 1] / z ** 2
            G = np.concatenate([np.broadcast_to(Rm, (len(p), 3, 3)), -Rm @ skew(fj["X"])], 2); Jf = Jp @ G
            # i -> j : p' = T^-1 Xi, observed in image j
            p2 = (fi["X"] - tv) @ Rm; z2 = np.maximum(p2[:, 2], 0.1); fx, fy, cx, cy = Kj
            e2 = np.stack([p2[:, 0] / z2 * fx + cx - fj["xy"][:, 0], p2[:, 1] / z2 * fy + cy - fj["xy"][:, 1]], 1)
            Jp2 = np.zeros((len(p2), 2, 3)); Jp2[:, 0, 0] = fx / z2; Jp2[:, 0, 2] = -fx * p2[:, 0] / z2 ** 2; Jp2[:, 1, 1] = fy / z2; Jp2[:, 1, 2] = -fy * p2[:, 1] / z2 ** 2
            G2 = np.concatenate([np.broadcast_to(-np.eye(3), (len(p2), 3, 3)), skew(p2)], 2); Jf2 = Jp2 @ G2
            ef = np.concatenate([e.ravel(), e2.ravel()]) / s_px; Jff = np.concatenate([Jf.reshape(-1, 6), Jf2.reshape(-1, 6)]) / s_px
            a = np.abs(ef); wf = np.where(a > 2.0, 2.0 / np.maximum(a, 1e-9), 1.0)                # Huber at 2 sigma
            rows.append(Jff); res.append(ef); wts.append(wf); st["feat_px"] = float(np.median(np.linalg.norm(np.concatenate([e, e2]), axis=1)))
        if use_dense:
            nd = 0
            for (Xs, Xt, nt, okt, fwd) in ((Sj, Xi_map, ni_map, oki, True), (Si, Xj_map, nj_map, okj, False)):
                Td = T if fwd else np.linalg.inv(T); r, n, idx, p = _dense(Td, Xs, Xt, nt, okt, K, near)
                if len(r) < 30: continue
                if fwd: G = np.concatenate([np.broadcast_to(Rm, (len(r), 3, 3)), -Rm @ skew(Xs[idx])], 2)
                else: G = np.concatenate([np.broadcast_to(-np.eye(3), (len(r), 3, 3)), skew(p)], 2)
                Jd = np.einsum("ni,nij->nj", n, G); sd = s_d + 0.005 * p[:, 2]; ed = r / sd; a = np.abs(ed); wd = np.where(a > 2.0, 2.0 / np.maximum(a, 1e-9), 1.0)
                wd = wd * min(1.0, n_eff / len(r))                                               # dense residuals are strongly correlated: cap their total weight
                rows.append(Jd / sd[:, None]); res.append(ed); wts.append(wd); nd += len(r)
                st["dense_cm" + ("_f" if fwd else "_b")] = float(np.median(np.abs(r)) * 100)
            st["n_dense"] = nd
        if not rows: return None, None, st
        Jm = np.concatenate(rows); rv = np.concatenate(res); wv = np.concatenate(wts); H = (Jm * wv[:, None]).T @ Jm; g = (Jm * wv[:, None]).T @ rv
        if it == iters: break
        try: dx = -np.linalg.solve(H + np.eye(6) * 1e-6 * np.trace(H) / 6, g)
        except np.linalg.LinAlgError: return None, None, st
        D = np.eye(4); D[:3, :3] = Rot.from_rotvec(dx[3:]).as_matrix(); D[:3, 3] = dx[:3]; T = T @ D
        if np.abs(dx).max() < 1e-5 and it >= 2: 
            pass
    dT = np.linalg.inv(T0) @ T; st["moved_cm"] = float(np.linalg.norm(dT[:3, 3]) * 100); st["moved_deg"] = float(np.degrees(np.linalg.norm(Rot.from_matrix(dT[:3, :3]).as_rotvec())))
    if st["moved_cm"] > max_move[0] * 100 or st["moved_deg"] > max_move[1]: return None, None, st
    return T, H, st
