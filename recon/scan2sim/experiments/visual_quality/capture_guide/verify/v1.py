import os
import sys, json, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
d = s2c.load(s2c.LAB); P=d["P_fix"]
for kw in [dict(), dict(seed=1), dict(step=5), dict(seed=1, step=5), dict(seed=2, step=5)]:
    c = s2c.driftcurve(d, P, **kw)
    print(kw, s2c.drift_score(c)); print([(x["gap_s"], x["pairs"], x["med_cm"]) for x in c])
t=d["t"]-d["t"][0]; print("dur", t[-1], len(t))
print(np.linalg.norm(np.diff(d["odometry"][:,2:5],axis=0),axis=1).sum())
# perimeter claim
