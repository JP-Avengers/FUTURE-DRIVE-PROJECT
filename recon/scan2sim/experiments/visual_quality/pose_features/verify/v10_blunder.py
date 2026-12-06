import sys, os, json
import numpy as np
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
R = r"<SCRATCH>/vt2/pose_features"
d = s2c.load(s2c.LAB); w, h = d["K"][0], d["K"][1]; P0 = d["P_fix"]; P1 = np.load(os.path.join(R, "out_lab", "poses.npy"))
ks = [503, 505, 507, 509, 757, 759, 761, 763, 765, 908, 910, 912, 1527, 1529, 1531]
A = s2c.scene_from_ply(d["mesh"]); B = s2c.scene_from_ply("build_lab_new/mesh_raw.ply"); rows = []
for k in ks:
    z = s2c.depth(d, k); val = z > 0.3; ph = s2c.color_small(d, k).astype(np.float32); r = [k]
    for s, P in ((A, P0), (B, P1)):
        img, hit, zr = s.view(P[k], d["K"], (w, h)); m = val & hit; e = np.abs(zr[m] - z[m]); r += [round(100 * float(np.median(e)), 1), round(float(np.abs(img.astype(np.float32) - ph).mean(-1)[hit].mean()), 1)]
    rows.append(r); print("kf %d  baseline: depth %.1f cm colour %.1f | new: depth %.1f cm colour %.1f" % tuple(r))
a = np.array(rows); print("median over these keyframes: baseline depth %.1f colour %.1f | new depth %.1f colour %.1f" % tuple(np.median(a[:, 1:], 0)))
json.dump(rows, open("v10_blunder.json", "w"))
print("focal full-res per keyframe: min %.0f max %.0f median %.0f; engine K fx*7.5 = %.0f" % (d["Kfull"][:, 0].min(), d["Kfull"][:, 0].max(), np.median(d["Kfull"][:, 0]), d["K"][2] * 1920 / d["K"][0]))
