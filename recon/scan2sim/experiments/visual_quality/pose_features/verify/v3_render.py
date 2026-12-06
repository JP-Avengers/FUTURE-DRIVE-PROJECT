"""render-vs-sensor check over many keyframes: coverage (holes), depth agreement, colour agreement with the photo"""
import sys, json, time, os
import numpy as np, cv2
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
R = r"<SCRATCH>/vt2/pose_features"
which = sys.argv[1]; every = int(sys.argv[2]) if len(sys.argv) > 2 else 20
job = s2c.LAB if which == "lab" else s2c.CORRIDOR
d = s2c.load(job); N = len(d["t"]); w, h = d["K"][0], d["K"][1]
Pn = np.load(os.path.join(R, "out_lab" if which == "lab" else "out_corridor", "poses.npy")); P0 = d["P_fix"]
items = [("baseline_stock", d["mesh"], P0), ("new_rebuilt", f"build_{which}_new/mesh_raw.ply", Pn)]
if os.path.exists(f"build_{which}_base/mesh_raw.ply"): items.insert(1, ("baseline_rebuilt", f"build_{which}_base/mesh_raw.ply", P0))
sc = [(n, s2c.scene_from_ply(p), P) for n, p, P in items]
ks = np.arange(3, N, every); rec = {n: [] for n, _, _ in items}
for k in ks:
    z = s2c.depth(d, k); val = z > 0.3; photo = s2c.color_small(d, k).astype(np.float32)
    if val.sum() < 2000: continue
    for n, s, P in sc:
        img, hit, zr = s.view(P[k], d["K"], (w, h))
        both = val & hit; e = np.abs(zr[both] - z[both])
        dc = np.abs(img.astype(np.float32) - photo).mean(-1)
        gx = cv2.Laplacian(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY), cv2.CV_32F)
        rec[n].append((k, hit.mean(), (val & ~hit).sum() / val.sum(), np.median(e), np.percentile(e, 90), (e > 0.10).mean(), dc[hit].mean(), float(np.var(gx[hit]))))
out = {}
for n in rec:
    a = np.array(rec[n]); out[n] = dict(views=len(a), hit_frac=round(float(a[:, 1].mean()), 4), sensor_valid_but_hole_pct=round(100 * float(a[:, 2].mean()), 3),
        depth_med_cm=round(100 * float(np.median(a[:, 3])), 2), depth_p90_cm_mean=round(100 * float(a[:, 4].mean()), 2), frac_gt10cm_pct=round(100 * float(a[:, 5].mean()), 2),
        colour_L1=round(float(a[:, 6].mean()), 2), laplacian_var=round(float(a[:, 7].mean()), 1))
    print(n, out[n], flush=True)
names = list(rec); a0 = np.array(rec[names[0]]); a1 = np.array(rec[names[-1]])
dh = a1[:, 2] - a0[:, 2]; dcol = a1[:, 6] - a0[:, 6]; dd = a1[:, 5] - a0[:, 5]
out["paired_new_minus_stock"] = dict(colour_L1_better_views=int((dcol < -0.2).sum()), colour_L1_worse_views=int((dcol > 0.2).sum()),
    hole_worst_views=[(int(a0[i, 0]), round(100 * float(dh[i]), 2)) for i in np.argsort(-dh)[:8]],
    colour_worst_views=[(int(a0[i, 0]), round(float(dcol[i]), 2)) for i in np.argsort(-dcol)[:8]], colour_best_views=[(int(a0[i, 0]), round(float(dcol[i]), 2)) for i in np.argsort(dcol)[:8]],
    gt10cm_worst_views=[(int(a0[i, 0]), round(100 * float(dd[i]), 2)) for i in np.argsort(-dd)[:8]], gt10cm_best_views=[(int(a0[i, 0]), round(100 * float(dd[i]), 2)) for i in np.argsort(dd)[:8]])
print(out["paired_new_minus_stock"])
json.dump(out, open(f"v3_render_{which}.json", "w"), indent=1)
