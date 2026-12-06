import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr, pf_eval as pe
d = s2c.load(s2c.LAB); t = d["t"] - d["t"][0]; Dall = pr.load_depths(d); K = d["K"]; N = len(t)
def pair_err(P, a, b):
    r = pp.dense_check(Dall[a], Dall[b], pp.se3_inv(P[b]) @ P[a], K, step=8, near=0.4)
    return r["med"] * 100 if (r["n"] >= 80 and r["agree"] >= 0.5) else None
ks = np.arange(0, N, 8); rng = np.random.default_rng(5); E = pickle.load(open("edges_v1_dense.pkl", "rb"))
ei = np.array([e["i"] for e in E]); ej = np.array([e["j"] for e in E])
P0 = d["P_fix"]; P1 = np.load("dev3_P.npy") if len(sys.argv) < 2 else np.load(sys.argv[1])
rows = []
for n in range(40000):
    a, b = sorted(rng.choice(ks, 2, replace=False)); 
    if t[b] - t[a] < 60: continue
    e0 = pair_err(P0, a, b)
    if e0 is None: continue
    near = int(((np.abs(t[ei] - t[a]) < 4) & (np.abs(t[ej] - t[b]) < 4)).sum()); rows.append((a, b, t[a], t[b], e0, pair_err(P1, a, b) or -1, near))
    if len(rows) >= 600: break
rows = np.array(rows); print("pairs", len(rows), "median e0", np.median(rows[:, 4]), "with loop edge within 4 s:", (rows[:, 6] > 0).mean())
for lo, hi in ((0, 2), (2, 4), (4, 8), (8, 100)):
    m = (rows[:, 4] >= lo) & (rows[:, 4] < hi); print(f"e0 in [{lo},{hi}) cm: {m.sum()} pairs, loop coverage {(rows[m, 6] > 0).mean():.2f}")
# time-time map of error: 60 s bins
B = 60; nb = int(np.ceil(t[-1] / B)); M = np.full((nb, nb), np.nan); C = np.zeros((nb, nb), int)
for ia in range(nb):
    for ib in range(ia, nb):
        m = (rows[:, 2] // B == ia) & (rows[:, 3] // B == ib)
        if m.sum() >= 3: M[ia, ib] = np.median(rows[m, 4]); C[ia, ib] = m.sum()
np.set_printoptions(linewidth=250, precision=1, suppress=True); print("median pair error (cm) by 60-s block of the two frames (rows = earlier, cols = later)"); print(M)
L = np.zeros((nb, nb), int)
for i, j in zip(ei, ej): L[int(t[i] // B), int(t[j] // B)] += 1
print("loop edges by block"); print(L)
