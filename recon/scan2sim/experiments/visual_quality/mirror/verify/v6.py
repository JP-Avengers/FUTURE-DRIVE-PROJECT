import json, sys, numpy as np
M = r"<SCRATCH>/vt2/mirror"
a = json.load(open(M + "/out_cor/result.json")); b = json.load(open(M + "/verify/out_cor/result.json"))
print("corridor rerun: proposals", b["proposals"], "mirrors", b["mirrors"], "glass", b["glass"], "faces removed", b["faces_removed"], "| regions identical to saved:", a["regions"] == b["regions"])
print("visual_drop any:", int(np.load(M + "/verify/out_cor/visual_drop.npy").sum()))
sys.path.insert(0, M); import mir
for tag, R in (("LAB", json.load(open(M + "/out_lab/result.json"))["regions"]), ("COR", b["regions"])):
    labs = [mir.judge(r) for r in R]; n = len(R)
    geo = [t["a_size"] and t["b_enclosed"] and t["b_off_floor"] for _, t in labs]; c = [t["c_depth_enough"] and t["c_depth_mirror"] for _, t in labs]; dph = [t["d_photo_mirror"] for _, t in labs]
    print(tag, "n", n, "labels", {l: sum(1 for x, _ in labs if x == l) for l in ("mirror", "glass", "none")}, "| a+b", sum(geo), "| c", sum(c), "| d", sum(dph), "| c&d", sum(x and y for x, y in zip(c, dph)), "| a+b&c", sum(x and y for x, y in zip(geo, c)), "| a+b&d", sum(x and y for x, y in zip(geo, dph)))
    # how far is the nearest non-mirror from passing if ONE test were dropped
    for drop in ("a_size", "b_enclosed", "b_off_floor", "c_depth_enough", "c_depth_mirror", "d_photo_mirror"):
        k = sum(1 for l, t in labs if all(v for kk, v in t.items() if kk != drop)); print("    mirrors if test", drop, "were dropped:", k)
    # relax enclosure thresholds / photo threshold
    for enc, side, ncc, ray in ((0.7, 0.5, 0.45, 0.6), (0.5, 0.3, 0.45, 0.6), (0.7, 0.5, 0.3, 0.6), (0.7, 0.5, 0.6, 0.6), (0.7, 0.5, 0.65, 0.6), (0.7, 0.5, 0.45, 0.8), (0.7, 0.8, 0.45, 0.6), (0.7, 0.85, 0.45, 0.6), (0.9, 0.5, 0.45, 0.6), (0.95, 0.5, 0.45, 0.6)):
        mir.RULE.update(enclosed=enc, side=side, ncc=ncc, ray_agree=ray); print("    enclosed>=%.2f side>=%.2f ncc>=%.2f ray>=%.2f -> mirrors %d" % (enc, side, ncc, ray, sum(1 for r in R if mir.judge(r)[0] == "mirror")))
    mir.RULE.update(enclosed=0.7, side=0.5, ncc=0.45, ray_agree=0.6)
