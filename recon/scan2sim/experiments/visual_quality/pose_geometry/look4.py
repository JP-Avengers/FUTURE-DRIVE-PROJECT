import sys, pickle, numpy as np, cv2
from fraglib import *
d = s2c.load(s2c.LAB); F = Frames(d); P = d["P_fix"]; Pr = d["P_raw"]; t = d["t"]
w, h, fx, fy, cx, cy = F.K; u, v = np.meshgrid(np.arange(w), np.arange(h))
def world(k, PP):
    z = F.D[k].astype(np.float32) / 1000; m = (z > 0.3) & (z < 3.5)
    return np.stack([(u[m] - cx) / fx * z[m], (v[m] - cy) / fy * z[m], z[m]], 1) @ PP[k][:3, :3].T + PP[k][:3, 3]
for k in (1016, 1952, 880, 1448, 832, 408, 912):
    X = world(k, P); hh, e = np.histogram(X[:, 2], bins=np.arange(-2.5, 1.5, 0.05)); top = np.argsort(-hh)[:4]
    up = P[k][:3, :3] @ np.array([0, -1, 0]); fwd = P[k][:3, :3] @ np.array([0, 0, 1])
    print(k, "t", round(t[k] - t[0]), "cam", np.round(P[k][:3, 3], 2), "raw-fix shift", np.round(Pr[k][:3, 3] - P[k][:3, 3], 2), "fwd", np.round(fwd, 2), "z range", round(float(X[:, 2].min()), 2), round(float(X[:, 2].max()), 2), "z peaks", [(round(float(e[i]), 2), int(hh[i])) for i in top], "depth med", round(float(np.median(F.D[k][F.D[k] > 0])) / 1000, 2))
