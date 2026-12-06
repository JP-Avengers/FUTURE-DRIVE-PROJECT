import os
"""M4: where does usable depth end (range histogram over all LAB keyframes)? + photo/depth panel at viewpoints with mirror, blinds, bookshelf"""
import sys, json, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
d = s2c.load(s2c.LAB); N = len(d["t"]); Z = []; near = far = tot = 0
for k in range(0, N, 4):
    z = s2c.depth(d, k).ravel(); Z.append(z[z > 0.05][::7]); 
Z = np.concatenate(Z); res = dict(n_pts=int(len(Z)), pct={str(q): round(float(np.percentile(Z, q)), 2) for q in (1, 5, 50, 95, 99, 99.9)}, max=round(float(Z.max()), 2),
  frac_lt_0p5=round(float((Z < .5).mean()), 3), frac_gt_3=round(float((Z > 3).mean()), 3), frac_gt_3p5=round(float((Z > 3.5).mean()), 3), frac_gt_4=round(float((Z > 4).mean()), 3))
print(res); json.dump(res, open("m4_lab.json", "w"), indent=1)
ks = [1776, 1650, 1032]; fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks]); tiles = []
for k in ks:
    im = cv2.resize(fr[int(d["row"][k])], (560, 420), interpolation=cv2.INTER_AREA)[:, :, ::-1].copy(); dm = s2c.depth(d, k)
    dv = cv2.applyColorMap(np.clip(dm / 4 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO); dv[dm <= 0.05] = 0; dv = cv2.resize(dv, (560, 420), interpolation=cv2.INTER_NEAREST)
    cv2.putText(im, f"#{k}", (6, 22), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 2); tiles.append(np.vstack([im, dv]))
cv2.imwrite("views_mirror_blinds.png", np.hstack(tiles))
