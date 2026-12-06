import os
"""M3: (a) short-gap pair error vs hand speed  (b) fraction of pixels with usable depth per keyframe; lowest keyframes -> contact sheet"""
import sys, json, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]; t = d["t"]; N = len(t); res = {}
od = d["odometry"]; sp = np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / np.diff(od[:, 0]); sm = np.convolve(sp, np.ones(60) / 60, mode="same")
spk = sm[np.clip(d["row"], 0, len(sm) - 1)]
w, h, fx, fy, cx, cy = d["K"]; u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8)); u, v = u.ravel(), v.ravel()
ks = np.arange(0, N, 2); D = {k: s2c.depth(d, k) for k in ks}
def pair(a, b):
    z = D[a][v, u]; m = (z > 0.3) & (z < 3.5); z = z[m]
    if len(z) < 100: return None
    X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ P[a][:3, :3].T + P[a][:3, 3]
    Xc = (X - P[b][:3, 3]) @ P[b][:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
    uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
    inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
    if inb.sum() < 120: return None
    dd = D[b][vv[inb], uu[inb]]; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); near = e < 0.4
    if near.sum() < 80 or near.mean() < 0.5: return None
    return float(np.median(e[near]))
rows = []
for i in range(len(ks) - 1):
    for j in (i + 1, i + 2):
        if j < len(ks) and t[ks[j]] - t[ks[i]] <= 3:
            e = pair(ks[i], ks[j])
            if e is not None: rows.append((max(spk[ks[i]], spk[ks[j]]), e, t[ks[j]] - t[ks[i]]))
R = np.array(rows); out = []
for lo, hi in [(0, .1), (.1, .2), (.2, .35), (.35, .6), (.6, 3)]:
    m = (R[:, 0] >= lo) & (R[:, 0] < hi); out.append(dict(speed_mps=f"{lo}-{hi}", pairs=int(m.sum()), med_cm=round(100 * float(np.median(R[m, 1])), 2) if m.sum() >= 10 else None))
print("pair error (gap<=3 s) by hand speed"); [print(o) for o in out]; res["by_speed"] = out
# (b) usable depth fraction
vf = np.array([float((s2c.depth(d, k) > 0.3).mean()) for k in range(N)]); res["valid_frac"] = dict(median=float(np.median(vf)), p10=float(np.percentile(vf, 10)), p5=float(np.percentile(vf, 5)), min=float(vf.min()))
res["valid_frac_views"] = {k: round(float(vf[k]), 3) for k in (0, 79, 1032, 1278, 1446, 1650, 1776)}
low = np.argsort(vf)[:400]; picks = []   # lowest, spread in time (>=20 keyframes apart)
for k in low:
    if all(abs(k - p) > 25 for p in picks): picks.append(int(k))
    if len(picks) == 8: break
res["lowest"] = [(p, round(float(vf[p]), 3)) for p in picks]; print(res["valid_frac"], res["valid_frac_views"], res["lowest"])
fr = s2c.read_frames(d["video"], [d["row"][k] for k in picks]); tiles = []
for k in picks:
    im = cv2.resize(fr[int(d["row"][k])], (480, 360), interpolation=cv2.INTER_AREA)[:, :, ::-1].copy()
    dm = D.get(k); dm = s2c.depth(d, k); dv = cv2.applyColorMap(np.clip(dm / 4 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO); dv[dm <= 0.3] = 0; dv = cv2.resize(dv, (480, 360), interpolation=cv2.INTER_NEAREST)
    cv2.putText(im, f"#{k} valid {vf[k]*100:.0f}%", (6, 22), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 2); tiles.append(np.vstack([im, dv]))
cv2.imwrite("lowdepth_sheet.png", np.hstack(tiles[:4])); cv2.imwrite("lowdepth_sheet2.png", np.hstack(tiles[4:8]))
json.dump(res, open("m3_lab.json", "w"), indent=1)
