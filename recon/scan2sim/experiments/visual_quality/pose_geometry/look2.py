import sys, pickle, numpy as np, cv2
from fraglib import *
d = s2c.load(s2c.LAB); F = Frames(d); P = d["P_fix"]; t = d["t"]
# reproduce the metric's pair selection
step = 8; ks = np.arange(0, len(t), step); tt = t[ks]; rng = np.random.default_rng(0); sel_pairs = {}
for lo, hi in s2c.BINS:
    I, J = np.nonzero((tt[None, :] - tt[:, None] > lo) & (tt[None, :] - tt[:, None] <= hi))
    if not len(I): continue
    sel = rng.permutation(len(I))[:3000]; r = []
    for a, b in zip(I[sel], J[sel]):
        e = kf_resid(F, P[ks[a]], P[ks[b]], ks[a], ks[b], grid=8)
        if e is not None: r.append((e, ks[a], ks[b]))
        if len(r) >= 500: break
    sel_pairs[(lo, hi)] = r; print(lo, hi, len(r), "median cm", round(100 * np.median([x[0] for x in r]), 2))
pickle.dump(sel_pairs, open("dev8/metric_pairs.pkl", "wb"))
def resid_map(ka, kb, sc=1000):
    w, h, fx, fy, cx, cy = F.K; u, v = np.meshgrid(np.arange(w), np.arange(h)); z = F.D[ka].astype(np.float32) / 1000; m = (z > 0.3) & (z < 3.5)
    X = np.stack([(u[m] - cx) / fx * z[m], (v[m] - cy) / fy * z[m], z[m]], 1) @ P[ka][:3, :3].T + P[ka][:3, 3]; Xc = (X - P[kb][:3, 3]) @ P[kb][:3, :3]; zz = Xc[:, 2]
    uu, vv = np.round(Xc[:, 0] / np.maximum(zz, 1e-3) * fx + cx).astype(int), np.round(Xc[:, 1] / np.maximum(zz, 1e-3) * fy + cy).astype(int); ok = (zz > 0.3) & (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
    out = np.zeros((h, w, 3), np.uint8); dd = F.D[kb][vv[ok], uu[ok]].astype(np.float32) / 1000; e = zz[ok] - dd; val = dd > 0.3
    col = np.zeros((ok.sum(), 3), np.uint8); col[:, 0] = np.clip(128 + e * sc, 0, 255); col[:, 2] = np.clip(128 - e * sc, 0, 255); col[:, 1] = 128 - np.clip(np.abs(e) * sc, 0, 128); col[~val] = 40
    out[v[m][ok], u[m][ok]] = col; return out
r = sorted(sel_pairs[(120, 240)] + sel_pairs[(240, 480)], key=lambda x: x[0]); pick = [r[int(q * (len(r) - 1))] for q in (0.3, 0.5, 0.6, 0.7, 0.8, 0.9, 0.97)]; rows = []
for e, ka, kb in pick:
    print("kf", ka, kb, "t", round(t[ka] - t[0]), round(t[kb] - t[0]), "resid cm", round(100 * e, 1))
    rows.append(np.hstack([F.color(ka), resid_map(ka, kb), F.color(kb), resid_map(kb, ka)]))
img = np.vstack(rows); cv2.imwrite("dev8/look2.png", img[:, :, ::-1])
