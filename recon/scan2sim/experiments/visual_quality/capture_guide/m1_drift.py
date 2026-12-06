import os
"""M1: full LAB drift curve with P_fix (same call as baseline) + CORRIDOR for reference + stats on how the capture was walked."""
import sys, json, time, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
out = {}
d = s2c.load(s2c.LAB); t0 = time.time()
c = s2c.driftcurve(d, d["P_fix"]); out["lab_curve"] = c; out["lab_score"] = s2c.drift_score(c)
print("LAB", time.time() - t0, out["lab_score"]); [print(x) for x in c]
t = d["t"]; out["duration_s"] = float(t[-1] - t[0]); out["n_keyframes"] = len(t)
# walking speed from keyframe positions (P_fix), 1 s windows
pos = d["P_fix"][:, :3, 3]; od = d["odometry"]
sp = np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / np.diff(od[:, 0])
# smooth over ~1 s (60 rows)
k = 60; sm = np.convolve(sp, np.ones(k) / k, mode="valid")
out["speed_mps"] = dict(median=float(np.median(sm)), p90=float(np.percentile(sm, 90)), mean=float(sm.mean()), frac_over_0p8=float((sm > .8).mean()))
out["path_length_m"] = float(np.sum(np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1)))
print(out["speed_mps"], out["path_length_m"], out["duration_s"])
json.dump(out, open("m1_lab.json", "w"), indent=1)
