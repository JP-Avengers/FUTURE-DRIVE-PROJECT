import os
"""own photo test: colours seen inside the mirror glass vs scan colours where the bounced rays land (zero-mean correlation over RGB), with flipped controls"""
import sys, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc
LAB = r"<SCRATCH>/lab/base"
G = vtc.read_prims(vtc.usd_path(LAB)); cam = vtc.cameras(LAB); N = len(cam["ids"]); w, h, fx, fy, cx, cy = cam["K"]; sc = vtc.Scene(vtc.base_parts(G, ("Visual",)))
g = np.load("geom.npz"); s, e1, e2, n, W_, H_ = g["s"], g["e1"], g["e2"], g["n"], float(g["W"]), float(g["H"])
mg = 0.07; nx, ny = 14, 20; a, b = np.meshgrid(np.linspace(mg, W_ - mg, nx), np.linspace(mg, H_ - mg, ny)); P = s[0] - 0.010 * n + a.reshape(-1, 1) * e1 + b.reshape(-1, 1) * e2
def ncc(x, y):
    x = x - x.mean(0); y = y - y.mean(0); d = np.sqrt((x * x).sum() * (y * y).sum()); return float((x * y).sum() / d) if d > 1e-9 else 0.0
res = []
for k in range(N):
    T = cam["T"][k]; c = T[:3, 3]; sd = float((c - P[0]) @ n)
    if sd < 0.25 or sd > 4.5: continue
    X = (P - c) @ T[:3, :3]; z = X[:, 2]; dist = np.linalg.norm(P - c, axis=1)
    with np.errstate(all="ignore"): u, v = X[:, 0] / z * fx + cx, X[:, 1] / z * fy + cy
    ok = (z > 0.2) & (sd / dist > 0.3) & (u > 3) & (u < w - 4) & (v > 3) & (v < h - 4)
    if ok.mean() < 0.9: continue
    ui, vi = np.clip(np.round(u).astype(int), 0, w - 1), np.clip(np.round(v).astype(int), 0, h - 1); dd = vtc.read_depth(cam["depth"][k])[vi, ui]
    if ((dd > 0) & (dd < z - 0.04 - 0.012 * z)).mean() > 0.05: continue            # something in front
    r = (P - c) / dist[:, None]; rr = r - 2 * (r @ n)[:, None] * n; t, pid, buv = sc.cast((P + 0.03 * n).astype(np.float32), rr.astype(np.float32)); pred, hit = sc.shade(t, pid, buv)
    if hit.mean() < 0.9: continue
    obs = cv2.imread(cam["color"][k])[:, :, ::-1][vi, ui].astype(np.float32) / 255
    if pred.std(0).mean() < 0.03 or obs.std(0).mean() < 0.02: continue
    o2 = obs.reshape(ny, nx, 3); p2 = pred.reshape(ny, nx, 3)
    res.append((k, ncc(obs, pred), ncc(o2, p2[:, ::-1]), ncc(o2, p2[::-1]), sd / float(np.median(dist))))
R = np.array(res); print("keyframes used", len(R), "| mirror hypothesis ncc median %.3f (p25 %.3f, min %.3f)" % (np.median(R[:, 1]), np.percentile(R[:, 1], 25), R[:, 1].min()), "| left-right flipped control %.3f | up-down flipped control %.3f" % (np.median(R[:, 2]), np.median(R[:, 3])), "| share of keyframes with ncc >= 0.45: %.2f" % (R[:, 1] >= 0.45).mean())
print([(int(r[0]), round(r[1], 2)) for r in R])
