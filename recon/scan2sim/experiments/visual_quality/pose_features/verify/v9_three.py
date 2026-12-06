import sys, json, os
import numpy as np, cv2
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
R = r"<SCRATCH>/vt2/pose_features"
d = s2c.load(s2c.LAB); N = len(d["t"]); w, h = d["K"][0], d["K"][1]
Pn = np.load(os.path.join(R, "out_lab", "poses.npy")); Pd = np.load(os.path.join(R, "abl_dense_only", "poses.npy")); P0 = d["P_fix"]
items = [("baseline", d["mesh"], P0), ("both", "build_lab_new/mesh_raw.ply", Pn), ("dense_only", "build_lab_dense_only/mesh_raw.ply", Pd)]
sc = [(n, s2c.scene_from_ply(p), P) for n, p, P in items]; rec = {n: [] for n, _, _ in items}
for k in np.arange(3, N, 20):
    z = s2c.depth(d, k); val = z > 0.3; photo = s2c.color_small(d, k).astype(np.float32)
    if val.sum() < 2000: continue
    for n, s, P in sc:
        img, hit, zr = s.view(P[k], d["K"], (w, h)); both = val & hit; e = np.abs(zr[both] - z[both])
        rec[n].append((np.median(e), (e > 0.10).mean(), np.abs(img.astype(np.float32) - photo).mean(-1)[hit].mean(), (val & ~hit).sum() / val.sum()))
out = {}
for n in rec:
    a = np.array(rec[n]); out[n] = dict(views=len(a), depth_med_cm=round(100 * float(np.median(a[:, 0])), 2), frac_gt10cm_pct=round(100 * float(a[:, 1].mean()), 2), colour_L1=round(float(a[:, 2].mean()), 2), hole_pct=round(100 * float(a[:, 3].mean()), 3)); print(n, out[n])
a, b = np.array(rec["both"]), np.array(rec["dense_only"]); dc = a[:, 2] - b[:, 2]
out["both_vs_dense_only_colour"] = dict(both_better_views=int((dc < -0.2).sum()), dense_only_better_views=int((dc > 0.2).sum()), mean_diff=round(float(dc.mean()), 3)); print(out["both_vs_dense_only_colour"])
out["violation_dense_only"] = s2c.violation_rate(d, "build_lab_dense_only/mesh_raw.ply", Pd); out["components_dense_only"] = s2c.components("build_lab_dense_only/mesh_raw.ply"); print(out["violation_dense_only"], out["components_dense_only"])
json.dump(out, open("v9_three.json", "w"), indent=1)
ks = [1446, 79, 1032]; s2c.compare(d, items, ks, "pics_three.png", size=(640, 480))
im = cv2.imread("pics_three.png")
for i, k in enumerate(ks): cv2.imwrite(f"pics_three_{k}.jpg", im[i * 480:(i + 1) * 480], [cv2.IMWRITE_JPEG_QUALITY, 92])
