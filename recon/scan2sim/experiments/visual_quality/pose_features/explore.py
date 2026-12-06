import os
import sys, time, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np
d = s2c.load(sys.argv[1]); t = d["t"]; N = len(t)
print("N", N, "t", t[0], t[-1], "K", d["K"], "Kfull0", d["Kfull"][0], "rows", d["row"][:5], d["row"][-3:], "od", d["odometry"].shape)
dt = np.diff(t); print("dt med/min/max", np.median(dt), dt.min(), dt.max())
for nm in ["P_raw", "P_fix"]:
    P = d[nm]; dp = np.linalg.norm(np.diff(P[:, :3, 3], axis=0), axis=1); 
    R = np.einsum("nij,nkj->nik", P[:-1, :3, :3].transpose(0,2,1), P[1:, :3, :3].transpose(0,2,1))
    ang = np.degrees(np.arccos(np.clip((np.trace(R, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    v = dp / dt; print(nm, "step m pct50/95/99/max", np.percentile(dp, [50, 95, 99, 100]).round(3), "speed", np.percentile(v, [50, 95, 99, 100]).round(2), "ang", np.percentile(ang, [50, 95, 99, 100]).round(1))
    print("  big speed idx", np.nonzero(v > 1.5)[0][:60], )
print("fix-raw shift cm", np.percentile(np.linalg.norm(d["P_fix"][:, :3, 3] - d["P_raw"][:, :3, 3], axis=1) * 100, [5, 50, 95, 100]).round(1))
print("extent", d["P_raw"][:, :3, 3].min(0).round(2), d["P_raw"][:, :3, 3].max(0).round(2))
# full odometry: steps at 60 Hz
od = d["odometry"]; p = od[:, 2:5]; s = np.linalg.norm(np.diff(p, axis=0), axis=1); print("od rows", len(od), "dt", np.median(np.diff(od[:, 0])), "step pct", np.percentile(s, [50, 99, 99.9, 100]).round(4))
big = np.nonzero(s > 0.03)[0]; print("60Hz steps > 3cm:", len(big), [(int(i), round(float(od[i, 0]), 1), round(float(s[i]) * 100, 1)) for i in big[:80]])
if len(sys.argv) > 2:
    t0 = time.time(); c = s2c.driftcurve(d, d["P_raw"]); print("raw", s2c.drift_score(c), [(x["gap_s"], x["pairs"], x["med_cm"]) for x in c], time.time() - t0)
    c = s2c.driftcurve(d, d["P_fix"]); print("fix", s2c.drift_score(c), [(x["gap_s"], x["pairs"], x["med_cm"]) for x in c])
