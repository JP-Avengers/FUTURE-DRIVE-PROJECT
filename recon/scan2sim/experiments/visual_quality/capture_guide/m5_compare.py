import os
"""M5: comparison picture (whole 12 min vs first 3 min) + corridor curve + mesh metrics of both"""
import sys, json, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
F3 = "<SCRATCH>/vt/one_first3/build/mesh_raw.ply"
d = s2c.load(s2c.LAB); P = d["P_fix"]; res = {}
t = d["t"] - d["t"][0]; n3 = int((t < 180).sum()); print("keyframes in first 180 s:", n3, "of", len(t))
res["n_first3"] = n3
s2c.compare(d, [("whole 12 min", d["mesh"], P), ("first 3 min only", F3, P)], [79, 0], "compare_12min_vs_3min.png")
sub = dict(d); fr = dict(d["fr"])
for k in ("times", "poses", "ids", "color", "depth"): fr[k] = fr[k][:n3]
sub["fr"] = fr; sub["t"] = d["t"][:n3]
res["viol_full"] = s2c.violation_rate(d, d["mesh"], P); res["viol_first3"] = s2c.violation_rate(sub, F3, P[:n3])
res["comp_full"] = s2c.components(d["mesh"]); res["comp_first3"] = s2c.components(F3)
print(res)
c = s2c.load(s2c.CORRIDOR); cc = s2c.driftcurve(c, c["P_fix"]); res["corridor_curve"] = cc; res["corridor_score"] = s2c.drift_score(cc)
res["corridor_dur_s"] = float(c["t"][-1] - c["t"][0]); [print(x) for x in cc]; print(res["corridor_score"], res["corridor_dur_s"])
json.dump(res, open("m5.json", "w"), indent=1)
