import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr
d = s2c.load(s2c.LAB); F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); P = d["P_fix"]; t = d["t"]; tt = t - t[0]
t0 = time.time(); C = pp.candidates2(F, P, t); print("candidates2", len(C), time.time() - t0, flush=True)
Dall = pr.load_depths(d); t0 = time.time()
R = pr.eval_pairs(d, F, P, C, Dall, guided=True); print("pairs evaluated", time.time() - t0, flush=True)
pickle.dump(R, open("pairs_lab_v2.pkl", "wb"))
acc = [r for r in R if pr.accept(r, pr.CRIT)]; print("accepted", len(acc), "with ninl>=12:", sum(1 for r in R if r.get("ninl", 0) >= 12))
np.set_printoptions(linewidth=250); B = 60; nb = 12; G = np.zeros((nb, nb), int); Cn = np.zeros((nb, nb), int)
for r in R: Cn[int(tt[r["i"]] // B), int(tt[r["j"]] // B)] += 1
for r in acc: G[int(tt[r["i"]] // B), int(tt[r["j"]] // B)] += 1
print(Cn); print(G); print("dt cm pct", np.percentile([r["dt"] * 100 for r in acc], [10, 50, 90, 99]).round(1), "dang", np.percentile([r["dang"] for r in acc], [10, 50, 90, 99]).round(2))
