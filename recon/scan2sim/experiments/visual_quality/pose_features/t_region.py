import sys, numpy as np, cv2
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); P0 = d["P_fix"]; P1 = np.load(sys.argv[1]); N = len(P0); t = d["t"]; w, h, fx, fy, cx, cy = d["K"]
u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8)); u, v = u.ravel(), v.ravel(); Dc = {}
def D(k):
    if k not in Dc: Dc[k] = s2c.depth(d, k)
    return Dc[k]
def pair(P, a, b):
    z = D(a)[v, u]; m = (z > 0.3) & (z < 3.5); z = z[m]
    if len(z) < 100: return None
    X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ P[a][:3, :3].T + P[a][:3, 3]
    Xc = (X - P[b][:3, 3]) @ P[b][:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
    uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
    inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
    if inb.sum() < 120: return None
    dd = D(b)[vv[inb], uu[inb]]; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); near = e < 0.4
    if near.sum() < 80 or near.mean() < 0.5: return None
    return float(np.median(e[near]))
for kref in (79, 1446, 0):
    z = D(kref); m = (z > 0.3) & (z < 3.0); vv_, uu_ = np.nonzero(m); zz = z[m]; X = np.stack([(uu_-cx)/fx*zz, (vv_-cy)/fy*zz, zz], 1) @ P0[kref][:3,:3].T + P0[kref][:3,3]; c = np.median(X, 0)
    rel = c[None] - P0[:, :3, 3]; dist = np.linalg.norm(rel, axis=1); cosang = np.einsum("ni,ni->n", rel, P0[:, :3, 2]) / np.maximum(dist, 1e-6)
    ks = np.nonzero((dist < 2.5) & (dist > 0.4) & (cosang > np.cos(np.radians(25))))[0]
    tt = t[ks]; cl = np.r_[0, np.cumsum(np.diff(tt) > 10)]; print(f"region of kf {kref}: {len(ks)} keyframes look at it, in {cl[-1]+1} separate passes; pass start times (s): {[int(tt[cl==c_][0]-t[0]) for c_ in range(cl[-1]+1)]}")
    rng = np.random.default_rng(0)
    for lo, hi in ((0, 3), (3, 10), (20, 1000)):
        I, J = np.nonzero((tt[None]-tt[:, None] > lo) & (tt[None]-tt[:, None] <= hi)); sel = rng.permutation(len(I))[:1500]; e0, e1 = [], []
        for a, b in zip(ks[I[sel]], ks[J[sel]]):
            x = pair(P0, a, b)
            if x is None: continue
            y = pair(P1, a, b)
            if y is not None: e0.append(x); e1.append(y)
            if len(e0) >= 400: break
        if len(e0) >= 10: print(f"   gap {lo}-{hi}s: {len(e0)} pairs  before med {100*np.median(e0):.2f} p90 {100*np.percentile(e0,90):.2f}  after med {100*np.median(e1):.2f} p90 {100*np.percentile(e1,90):.2f} cm")
