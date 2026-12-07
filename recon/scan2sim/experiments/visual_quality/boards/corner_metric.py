"""모서리 지표: 키프레임에서 본 화소 가운데 '두 면이 만나는 선에서 10 cm 안'인 것이 판(곧은 면)에 닿은 비율 · 흰 화소. 가장 달라진 자리 2곳의 전후 그림."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt, cmpv
job, a, b, png = sys.argv[1:5]; G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); planes, _ = vt.find_planes(c, n, ar, lambda s: None)
cam = vtc.cameras(job); sc = [cmpv.scenes(job, o)[2] for o in (a, b)]; W, H = 160, 120; w, h, fx, fy, cx, cy = cam["K"]; s = W / w
u, v = np.meshgrid((np.arange(W) + .5) / s - .5, (np.arange(H) + .5) / s - .5); dc = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], -1); dc /= np.linalg.norm(dc, axis=-1, keepdims=True)
tot = np.zeros(2); onsheet = np.zeros(2); white = np.zeros(2); npx = 0; per = []
for k in range(0, len(cam["ids"]), 20):
    T = cam["T"][k]; d = (dc @ T[:3, :3].T).astype(np.float32); row = []
    for i, S_ in enumerate(sc):
        t, pid, _ = S_.cast(T[:3, 3], d.reshape(-1, 3)); hit = np.isfinite(t); X = T[:3, 3] + d.reshape(-1, 3)[hit] * t[hit][:, None]
        near = np.zeros(len(X), np.int32)
        for p in planes: near += (np.abs(X @ p["n"] - p["d"]) < 0.10)
        cor = near >= 2; sh = S_.TX[pid[hit]] >= 0; tot[i] += cor.sum(); onsheet[i] += (cor & sh).sum(); white[i] += (~hit).sum(); row.append((cor & sh).sum())
    npx += W * H; per.append((row[1] - row[0], k))
print("모서리 화소 가운데 판에 닿은 비율: 전 %.1f%% → 후 %.1f%%   · 흰 화소: 전 %.3f%% → 후 %.3f%%" % (100 * onsheet[0] / tot[0], 100 * onsheet[1] / tot[1], 100 * white[0] / npx, 100 * white[1] / npx))
ks = [k for _, k in sorted(per, reverse=True)[:12] if not (abs(k - 0) < 30 or abs(k - 1450) < 30 or abs(k - 1776) < 30 or abs(k - 1920) < 30)][:2]
fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); rows = []
for k in ks:
    ph = cv2.resize(fr[int(cam["row"][k])], (620, 465), interpolation=cv2.INTER_AREA); g = np.full((465, 4, 3), 40, np.uint8)
    rows.append(np.hstack([cmpv.label(ph, f"photo #{k}"), g, cmpv.label(sc[0].view(cam["T"][k], cam["K"], (620, 465))[0], "before"), g, cmpv.label(sc[1].view(cam["T"][k], cam["K"], (620, 465))[0], "after: corners extended")]))
cv2.imwrite(png, np.vstack(rows)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88]); print("그림 자리", ks)
