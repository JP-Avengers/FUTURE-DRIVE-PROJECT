"""show the photos that look at a proposal: python lookreg.py <job> <props.json> <index in json> <out.jpg>"""
import sys, json, numpy as np, cv2, mir, vtc, vt
job, pj, qi, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
r = json.load(open(pj))[qi]; cam = vtc.cameras(job); n = np.array(r["n"]); d = r["d"]
e2 = np.array([0, 0, 1.0]); e1 = np.cross(e2, n); xs, zs = r["x"], r["z"]
corners = np.array([n * d + x * e1 + z * e2 for x, z in ((xs[0], zs[0]), (xs[1], zs[0]), (xs[1], zs[1]), (xs[0], zs[1]))]); ctr = corners.mean(0)
w, h, fx, fy, cx, cy = cam["K"]; best = []
for k in range(len(cam["ids"])):
    T = cam["T"][k]; c = T[:3, 3]; s = c @ n - d
    if s < 0.3 or s > 4.5: continue
    X = (corners - c) @ T[:3, :3]
    if (X[:, 2] < 0.2).any(): continue
    u, v = X[:, 0] / X[:, 2] * fx + cx, X[:, 1] / X[:, 2] * fy + cy
    if (u < 5).any() or (u > w - 5).any() or (v < 5).any() or (v > h - 5).any(): continue
    cosv = s / np.linalg.norm(ctr - c); best.append((cosv, k, u, v))
print(len(best), "keyframes see the whole box"); best.sort(key=lambda a: -a[0]); pick = best[:2] + best[len(best) // 2:len(best) // 2 + 1] + best[-1:]
fr = vt.read_frames(cam["video"], [cam["row"][k] for _, k, _, _ in pick]); tiles = []
for cosv, k, u, v in pick:
    im = cv2.resize(fr[int(cam["row"][k])], (800, 600), interpolation=cv2.INTER_AREA).copy(); s = 800 / w
    cv2.polylines(im, [np.round(np.c_[u, v] * s).astype(np.int32)], True, (255, 0, 0), 2); cv2.putText(im, f"#{k} cos {cosv:.2f}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
    dp = vtc.read_depth(cam["depth"][k]); dv = cv2.applyColorMap((np.clip(dp / 6.0, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)[:, :, ::-1].copy(); dv[dp <= 0] = 0
    dv = cv2.resize(dv, (800, 600), interpolation=cv2.INTER_NEAREST); cv2.polylines(dv, [np.round(np.c_[u, v] * s).astype(np.int32)], True, (255, 255, 255), 1)
    tiles.append(np.hstack([im, dv]))
cv2.imwrite(out, np.vstack(tiles)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85])
