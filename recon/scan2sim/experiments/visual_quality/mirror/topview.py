"""plan view (from above) of the scan around the mirror: grey = kept faces between mirror bottom and top height, red = removed as phantom (behind the wall), orange = removed on the wall inside the patch"""
import sys, os, json, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, vt
job, out, png = sys.argv[1:4]; G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(out, "visual_drop.npy"))
s = np.load(os.path.join(out, "sheet_000.npz"))["v"]; ctr = s.mean(0); nn = np.cross(s[1] - s[0], s[3] - s[0]); nn /= np.linalg.norm(nn); z0, z1 = s[:, 2].min(), s[:, 2].max()
R = 3.0; sc = 150; W = int(2 * R * sc); img = np.full((W, W, 3), 255, np.uint8)
sel = (c[:, 2] > z0) & (c[:, 2] < z1) & (np.abs(c[:, 0] - ctr[0]) < R) & (np.abs(c[:, 1] - ctr[1]) < R)
def px(p): return np.clip(((p[:, 0] - ctr[0] + R) * sc).astype(int), 0, W - 1), np.clip(((ctr[1] + R - p[:, 1]) * sc).astype(int), 0, W - 1)
u, v = px(c[sel & ~drop]); img[v, u] = (150, 150, 150)
off = c @ nn - ctr @ nn; beh = sel & drop & (off < -0.05); onw = sel & drop & ~beh
u, v = px(c[beh]); img[v, u] = (230, 30, 30); u, v = px(c[onw]); img[v, u] = (255, 150, 0)
u, v = px(s); cv2.line(img, (int(u.min()), int(v[np.argmin(u)])), (int(u.max()), int(v[np.argmax(u)])), (0, 90, 255), 3)
cv2.putText(img, "plan view, heights %.2f-%.2f m | blue = mirror patch | red = removed behind wall | grey = kept" % (z0, z1), (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
for i in range(0, W, sc): cv2.line(img, (i, W - 8), (i, W - 1), (0, 0, 0), 1)
cv2.imwrite(png, img[:, :, ::-1]); print("behind faces in slab", int(beh.sum()), "on-wall", int(onw.sum()), "depth behind (m) p50/p95/max", np.round(np.percentile(-off[drop & (off < -0.05)], [50, 95, 100]), 2))
