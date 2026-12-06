import sys, pickle, numpy as np, cv2
from fraglib import *
d = s2c.load(s2c.LAB); F = Frames(d); P = d["P_fix"]; t = d["t"]
w, h, fx, fy, cx, cy = F.K; u, v = np.meshgrid(np.arange(w), np.arange(h))
ka, kb = 1016, 1952
z = F.D[ka].astype(np.float32) / 1000; m = (z > 0.3) & (z < 3.5)
X = np.stack([(u[m] - cx) / fx * z[m], (v[m] - cy) / fy * z[m], z[m]], 1) @ P[ka][:3, :3].T + P[ka][:3, 3]
Xc = (X - P[kb][:3, 3]) @ P[kb][:3, :3]; zz = Xc[:, 2]; uu = np.round(Xc[:, 0] / np.maximum(zz, 1e-3) * fx + cx).astype(int); vv = np.round(Xc[:, 1] / np.maximum(zz, 1e-3) * fy + cy).astype(int)
ok = (zz > 0.3) & (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h); dd = F.D[kb][vv[ok], uu[ok]].astype(np.float32) / 1000
print("A points", m.sum(), "project into B", ok.sum(), "B valid", (dd > 0.3).sum()); e = zz[ok] - dd; val = dd > 0.3
print("world xyz of those A points: min", X[ok].min(0).round(2), "max", X[ok].max(0).round(2)); print("zz range", zz[ok].min(), zz[ok].max(), "dd range", dd[val].min(), dd[val].max(), "e pct", np.percentile(e[val], [5, 25, 50, 75, 95]).round(3))
zb = F.D[kb].astype(np.float32) / 1000; mb = zb > 0.3
Xb = np.stack([(u[mb] - cx) / fx * zb[mb], (v[mb] - cy) / fy * zb[mb], zb[mb]], 1) @ P[kb][:3, :3].T + P[kb][:3, 3]; print("B world min", Xb.min(0).round(2), "max", Xb.max(0).round(2), "B raw depth min/max", zb[mb].min(), zb.max(), "invalid frac", 1 - mb.mean(), "B zero frac", (F.D[kb] == 0).mean())
print("A world all min", X.min(0).round(2), "max", X.max(0).round(2))
