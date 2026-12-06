import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr
d = s2c.load(s2c.LAB); F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); P = d["P_fix"]; t = d["t"]
t0 = time.time(); C = pp.candidates(F, P, t, stride=1); print("candidates", len(C), time.time() - t0)
Dall = pr.load_depths(d); print("depths", time.time() - t0)
R = pr.eval_pairs(d, F, P, C, Dall); print("pairs evaluated", time.time() - t0)
pickle.dump(R, open("pairs_lab_v1.pkl", "wb"))
acc = [r for r in R if pr.accept(r, pr.CRIT)]; print("accepted", len(acc), "with ninl>=12:", sum(1 for r in R if r.get("ninl", 0) >= 12))
gap = np.array([t[r["j"]] - t[r["i"]] for r in acc]); print("gap hist", np.histogram(gap, [0, 30, 60, 120, 240, 480, 900])[0])
print("dt cm pct", np.percentile([r["dt"] * 100 for r in acc], [10, 50, 90, 99]).round(1), "dang", np.percentile([r["dang"] for r in acc], [10, 50, 90, 99]).round(2))
