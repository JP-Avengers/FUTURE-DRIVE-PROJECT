import os
import sys, time, numpy as np, cv2, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
for job in (s2c.LAB, s2c.CORRIDOR):
    d = s2c.load(job)
    for nm in ("P_fix", "P_raw"):
        t0=time.time(); c = s2c.driftcurve(d, d[nm]); print(nm, s2c.drift_score(c), [ (x["gap_s"], x["pairs"], x["med_cm"], x["p90_cm"]) for x in c], round(time.time()-t0,1))
    od = d["odometry"]; p = od[:,2:5]; acc = np.linalg.norm(p[2:]-2*p[1:-1]+p[:-2],axis=1)
    print("60Hz 2nd diff: med %.5f p99 %.5f p99.9 %.5f max %.5f"%(np.median(acc), np.percentile(acc,99), np.percentile(acc,99.9), acc.max()))
    big = np.nonzero(acc > 0.004)[0]; print(len(big), big[:60], np.round(acc[big[:60]],4))
    print(open(job+"/input_map/stray_meta.json",encoding="utf-8").read()[:1500])
