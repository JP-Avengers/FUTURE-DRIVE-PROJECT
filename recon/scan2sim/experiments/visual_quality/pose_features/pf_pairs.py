"""Loop-edge candidates from poses, SIFT matching, 3D-3D RANSAC + Kabsch, spread and dense-verification filters."""
import numpy as np, cv2, time

def se3_inv(T):
    R, t = T[..., :3, :3], T[..., :3, 3]; Ti = np.zeros_like(T); Ti[..., 3, 3] = 1
    Ti[..., :3, :3] = np.swapaxes(R, -1, -2); Ti[..., :3, 3] = -np.einsum("...ji,...j->...i", R, t); return Ti

def rot_angle_deg(R):
    return np.degrees(np.arccos(np.clip((np.trace(R, axis1=-2, axis2=-1) - 1) / 2, -1, 1)))

def candidates(F, P, t, min_gap=20.0, bucket=20.0, per_bucket=1, max_per_frame=12, look_tol=1.5, ang_max=50.0, cam_max=3.0, min_feat=60, stride=1, rng=None):
    """pairs (i<j) from different passes whose views should overlap according to the poses (drift tolerance ~look_tol).
    Per frame i: partners grouped in time buckets, best `per_bucket` per bucket by a view-similarity score."""
    N = len(t); ok = np.array([f is not None and len(f["xy"]) >= min_feat for f in F])
    look = np.zeros((N, 3)); dirs = P[:, :3, 2].copy(); cen = P[:, :3, 3]
    for k in range(N):
        if ok[k]: look[k] = np.median(F[k]["X"], 0) @ P[k][:3, :3].T + P[k][:3, 3]
    idx = np.nonzero(ok)[0]; pairs = []
    for i in idx[::stride]:
        m = ok & (np.abs(t - t[i]) > min_gap)
        dl = np.linalg.norm(look - look[i], axis=1); ca = dirs @ dirs[i]; dc = np.linalg.norm(cen - cen[i], axis=1)
        m &= (dl < look_tol) & (ca > np.cos(np.radians(ang_max))) & (dc < cam_max)
        js = np.nonzero(m)[0]
        if not len(js): continue
        score = dl[js] / look_tol + (1 - ca[js]) * 2 + dc[js] / cam_max       # smaller = more similar view
        b = np.floor((t[js] - t[0]) / bucket).astype(int); sel = []
        for bb in np.unique(b):
            q = js[b == bb][np.argsort(score[b == bb])[:per_bucket]]; sel += [(float(score[js == x][0]), int(x)) for x in q]
        sel.sort(); pairs += [(min(i, j), max(i, j)) for _, j in sel[:max_per_frame]]
    return sorted(set(pairs))

def match(fa, fb, ratio=0.8):
    """mutual nearest neighbour + ratio test on RootSIFT -> index arrays"""
    A, B = fa["des"].astype(np.float32), fb["des"].astype(np.float32)
    S = A @ B.T                                                   # similarity (larger = closer); |a|^2 ~ const (RootSIFT)
    d2 = (A * A).sum(1)[:, None] + (B * B).sum(1)[None, :] - 2 * S
    ia = np.argmin(d2, 1); 
    if d2.shape[1] < 2: return np.zeros(0, int), np.zeros(0, int)
    p = np.partition(d2, 1, axis=1)[:, :2]; good = p[:, 0] < (ratio ** 2) * p[:, 1]
    ib = np.argmin(d2, 0); mutual = ib[ia] == np.arange(len(A))
    m = good & mutual; return np.nonzero(m)[0], ia[m]

def kabsch(X, Y, w=None):
    """R, t minimising |R X + t - Y| (batched over leading dims)"""
    if w is None: w = np.ones(X.shape[:-1])
    w = w / w.sum(-1, keepdims=True); mx = (X * w[..., None]).sum(-2, keepdims=True); my = (Y * w[..., None]).sum(-2, keepdims=True)
    H = np.einsum("...ni,...nj->...ij", (X - mx) * w[..., None], Y - my); U, S, Vt = np.linalg.svd(H)
    dsg = np.sign(np.linalg.det(np.einsum("...ji,...kj->...ik", Vt, U))); Dm = np.zeros(H.shape); Dm[..., 0, 0] = 1; Dm[..., 1, 1] = 1; Dm[..., 2, 2] = dsg
    R = np.einsum("...ji,...jk,...lk->...il", Vt, Dm, U); tt = my[..., 0, :] - np.einsum("...ij,...j->...i", R, mx[..., 0, :]); return R, tt

def ransac(X, Y, iters=300, thr0=0.015, thr_z=0.015, rng=None):
    """rigid T (Y ~ R X + t) from 3D-3D matches. threshold grows with depth (LiDAR noise). -> T(4x4), inlier mask"""
    n = len(X); rng = rng or np.random.default_rng(0)
    if n < 6: return None, None
    thr = thr0 + thr_z * np.maximum(X[:, 2], Y[:, 2])
    idx = np.stack([rng.permutation(n)[:3] for _ in range(iters)]); R, tt = kabsch(X[idx], Y[idx])
    E = np.linalg.norm(np.einsum("kij,nj->kni", R, X) + tt[:, None, :] - Y[None], axis=2); cnt = (E < thr[None]).sum(1); b = int(np.argmax(cnt)); inl = E[b] < thr
    for _ in range(4):
        if inl.sum() < 4: return None, None
        Rb, tb = kabsch(X[inl], Y[inl]); e = np.linalg.norm(X @ Rb.T + tb - Y, axis=1); new = e < thr
        if (new == inl).all(): break
        inl = new
    if inl.sum() < 4: return None, None
    Rb, tb = kabsch(X[inl], Y[inl]); T = np.eye(4); T[:3, :3] = Rb; T[:3, 3] = tb; return T, inl

def hull_frac(xy, W=960, H=720):
    if len(xy) < 3: return 0.0
    return float(cv2.contourArea(cv2.convexHull(xy.astype(np.float32))) / (W * H))

def dense_check(Da, Db, T_ba, K, step=4, near=0.06):
    """reproject depth of a into b with T_ba (a-cam -> b-cam): overlap fraction, median |dz| over agreeing pixels, fraction agreeing, fraction seen-through"""
    w, h, fx, fy, cx, cy = K; u, v = np.meshgrid(np.arange(step // 2, w, step), np.arange(step // 2, h, step)); u, v = u.ravel(), v.ravel()
    z = Da[v, u]; m = (z > 0.3) & (z < 4.0); z = z[m]
    if len(z) < 50: return dict(ov=0.0, med=9.0, agree=0.0, n=0)
    X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ T_ba[:3, :3].T + T_ba[:3, 3]; zz = X[:, 2]; ok = zz > 0.3
    uu, vv = np.round(X[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(X[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
    inb = (uu >= 1) & (uu < w - 1) & (vv >= 1) & (vv < h - 1); dd = Db[vv[inb], uu[inb]]; val = dd > 0.3
    if val.sum() < 50: return dict(ov=float(inb.sum() / len(z)), med=9.0, agree=0.0, n=int(val.sum()))
    e = zz[inb][val] - dd[val]; a = np.abs(e) < near
    return dict(ov=float(val.sum() / len(z)), med=float(np.median(np.abs(e[a]))) if a.sum() > 20 else 9.0, agree=float(a.mean()), n=int(val.sum()), through=float((e < -near).mean()))

def match_guided(fa, fb, T_ab, gate=0.45, ratio=0.85, max_d2=0.45):
    """like match(), but a feature of b may only match features of a that lie within `gate` metres of where the prior pose T_ab (b-cam -> a-cam)
    puts it (both have LiDAR depth) and have a similar size. Removes most distractors, so the ratio test can be milder. -> ia, ib"""
    A, B = fa["des"].astype(np.float32), fb["des"].astype(np.float32)
    if len(A) < 2 or len(B) < 2: return np.zeros(0, int), np.zeros(0, int)
    pb = fb["X"] @ T_ab[:3, :3].T.astype(np.float32) + T_ab[:3, 3].astype(np.float32)
    g2 = ((fa["X"] ** 2).sum(1)[:, None] + (pb ** 2).sum(1)[None, :] - 2 * fa["X"] @ pb.T) < gate * gate
    # apparent size must agree with the depth ratio within a factor 2 (SIFT scale * depth ~ physical size)
    sa = (fa["sz"] * fa["X"][:, 2])[:, None]; sb = (fb["sz"] * fb["X"][:, 2])[None, :]; g2 &= (sa < 2.0 * sb) & (sb < 2.0 * sa)
    d2 = (A * A).sum(1)[:, None] + (B * B).sum(1)[None, :] - 2 * (A @ B.T); d2 = np.where(g2, d2, np.float32(1e12)) / np.float32(512.0 * 512.0)
    ia = np.argmin(d2, 1); p = np.partition(d2, 1, axis=1)[:, :2]; good = (p[:, 0] < max_d2) & (p[:, 0] < (ratio ** 2) * p[:, 1])
    ib = np.argmin(d2, 0); mutual = ib[ia] == np.arange(len(A)); m = good & mutual; return np.nonzero(m)[0], ia[m]

def candidates2(F, P, t, min_gap=20.0, bucket=15.0, per_bucket=2, sep=2.0, max_per_frame=20, look_tol=1.5, ang_max=55.0, cam_max=3.0, min_feat=40, min_vis=0.3, stride=1):
    """pairs (i<j) from different passes whose views overlap according to the poses. Per frame i and per time bucket the `per_bucket` most similar
    views (at least `sep` s apart). Overlap test: share of j's feature points that fall inside i's image under the prior (and vice versa) >= min_vis."""
    N = len(t); ok = np.array([f is not None and len(f["xy"]) >= min_feat for f in F]); look = np.zeros((N, 3)); dirs = P[:, :3, 2].copy(); cen = P[:, :3, 3]
    Xw = [None] * N
    for k in range(N):
        if ok[k]: Xw[k] = F[k]["X"][::4] @ P[k][:3, :3].T + P[k][:3, 3]; look[k] = np.median(Xw[k], 0)
    def vis(a, b):                                   # share of a's points inside b's view (tan half-fov ~ 0.71 x 0.53, with a margin for drift)
        X = (Xw[a] - cen[b]) @ P[b][:3, :3]; z = X[:, 2]; return float(((z > 0.15) & (np.abs(X[:, 0]) < 0.85 * z) & (np.abs(X[:, 1]) < 0.65 * z)).mean())
    pairs = set()
    for i in np.nonzero(ok)[0][::stride]:
        dl = np.linalg.norm(look - look[i], axis=1); ca = dirs @ dirs[i]; dc = np.linalg.norm(cen - cen[i], axis=1)
        m = ok & (np.abs(t - t[i]) > min_gap) & (dl < look_tol) & (ca > np.cos(np.radians(ang_max))) & (dc < cam_max); js = np.nonzero(m)[0]
        if not len(js): continue
        score = dl[js] / look_tol + (1 - ca[js]) * 2 + dc[js] / cam_max; b = np.floor((t[js] - t[0]) / bucket).astype(int); sel = []
        for bb in np.unique(b):
            q = js[b == bb][np.argsort(score[b == bb])]; got = []
            for x in q:
                if all(abs(t[x] - t[y]) >= sep for y in got) and min(vis(x, i), vis(i, x)) >= min_vis: got.append(x)
                if len(got) >= per_bucket: break
            sel += [(float(score[js == x][0]), int(x)) for x in got]
        sel.sort(); pairs.update((min(i, j), max(i, j)) for _, j in sel[:max_per_frame])
    return sorted(pairs)
