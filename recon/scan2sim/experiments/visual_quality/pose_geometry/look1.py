import sys, pickle, numpy as np, cv2
from fraglib import *
d = s2c.load(s2c.LAB); F = Frames(d); P = d["P_fix"]; E = pickle.load(open("dev8/edges_geo.pkl", "rb")); segs = E["segs"]; t = d["t"]
def resid_map(ka, kb):
    w, h, fx, fy, cx, cy = F.K; u, v = np.meshgrid(np.arange(w), np.arange(h)); z = F.D[ka].astype(np.float32) / 1000; m = (z > 0.3) & (z < 3.5)
    X = np.stack([(u[m] - cx) / fx * z[m], (v[m] - cy) / fy * z[m], z[m]], 1) @ P[ka][:3, :3].T + P[ka][:3, 3]; Xc = (X - P[kb][:3, 3]) @ P[kb][:3, :3]; zz = Xc[:, 2]
    uu, vv = np.round(Xc[:, 0] / np.maximum(zz, 1e-3) * fx + cx).astype(int), np.round(Xc[:, 1] / np.maximum(zz, 1e-3) * fy + cy).astype(int); ok = (zz > 0.3) & (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
    out = np.zeros((h, w, 3), np.uint8); dd = F.D[kb][vv[ok], uu[ok]].astype(np.float32) / 1000; e = zz[ok] - dd; val = dd > 0.3
    col = np.zeros((ok.sum(), 3), np.uint8); col[:, 0] = np.clip(128 + e * 800, 0, 255); col[:, 2] = np.clip(128 - e * 800, 0, 255); col[:, 1] = 128 - np.clip(np.abs(e) * 800, 0, 128); col[~val] = 40
    out[v[m][ok], u[m][ok]] = col; return out
rows = []
for (i, j) in [(35, 43), (54, 64), (38, 51), (20, 45)]:
    best = None
    for ka in segs[i][::3]:
        for kb in segs[j][::3]:
            e = kf_resid(F, P[ka], P[kb], ka, kb)
            if e is not None and (best is None or e > best[0]): best = (e, ka, kb)
    e, ka, kb = best; print(i, j, "kf", ka, kb, "t", t[ka] - t[0], t[kb] - t[0], "resid cm", 100 * e)
    da = cv2.applyColorMap(np.clip(F.D[ka] / 3500 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_JET)[:, :, ::-1]; db = cv2.applyColorMap(np.clip(F.D[kb] / 3500 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_JET)[:, :, ::-1]
    rows.append(np.hstack([F.color(ka), da, resid_map(ka, kb), F.color(kb), db]))
img = np.vstack(rows); img = cv2.resize(img, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_NEAREST); cv2.imwrite("dev8/look1.png", img[:, :, ::-1])
