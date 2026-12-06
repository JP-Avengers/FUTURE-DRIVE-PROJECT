import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr, pf_eval as pe, pf_refine as rf
d = s2c.load(s2c.LAB); t = d["t"]; tt = t - t[0]; F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); Dall = pr.load_depths(d); PA = np.load("PA.npy"); K = d["K"]
np.set_printoptions(linewidth=250, precision=1, suppress=True); B = 60; nb = 12
# 1) block matrix of pair errors before / after stage A
def pair_err(P, a, b):
    r = pp.dense_check(Dall[a], Dall[b], pp.se3_inv(P[b]) @ P[a], K, step=8, near=0.4); return r["med"] * 100 if (r["n"] >= 80 and r["agree"] >= 0.5) else None
rng = np.random.default_rng(5); rows = []
for n in range(60000):
    a, b = sorted(rng.choice(len(t), 2, replace=False))
    if tt[b] - tt[a] < 60: continue
    e0 = pair_err(d["P_fix"], a, b)
    if e0 is None: continue
    rows.append((tt[a] // B, tt[b] // B, e0, pair_err(PA, a, b) or np.nan))
    if len(rows) >= 1500: break
rows = np.array(rows); M0 = np.full((nb, nb), np.nan); M1 = M0.copy()
for a in range(nb):
    for b in range(a, nb):
        m = (rows[:, 0] == a) & (rows[:, 1] == b)
        if m.sum() >= 4: M0[a, b] = np.median(rows[m, 2]); M1[a, b] = np.nanmedian(rows[m, 3])
print("pair error by block, baseline"); print(M0); print("after stage A (features)"); print(M1)
print("all pairs gap>60: median before", np.median(rows[:, 2]).round(2), "after", np.nanmedian(rows[:, 3]).round(2))
# 2) dense attempts with a wide basin, on candidate pairs
C = pp.candidates2(F, PA, t, look_tol=1.0); e0 = dict(xy=np.zeros((0, 2)), X=np.zeros((0, 3))); S = []
sub = [C[i] for i in np.random.default_rng(0).permutation(len(C))[:500]]
for i, j in sub:
    T0 = pp.se3_inv(PA[i]) @ PA[j]; a0 = pp.dense_check(Dall[j], Dall[i], T0, K)
    T, H, st = rf.refine(T0, e0, e0, None, None, Dall[i], Dall[j], K, use_feat=False, near0=0.25, near=0.06, iters=12, max_move=(0.3, 12.0))
    if T is None: S.append((tt[i] // B, tt[j] // B, a0["med"] * 100, a0["agree"], np.nan, np.nan, st.get("moved_cm", np.nan), a0["ov"])); continue
    a1 = pp.dense_check(Dall[j], Dall[i], T, K); S.append((tt[i] // B, tt[j] // B, a0["med"] * 100, a0["agree"], a1["med"] * 100, a1["agree"], st["moved_cm"], a1["ov"]))
S = np.array(S); print("dense wide-basin on 500 candidates: before med/agree", np.nanmedian(S[:, 2]).round(2), np.nanmedian(S[:, 3]).round(2), "after", np.nanmedian(S[:, 4]).round(2), np.nanmedian(S[:, 5]).round(2), "moved cm pct", np.nanpercentile(S[:, 6], [25, 50, 75, 90]).round(1))
ok = (S[:, 5] >= 0.75) & (S[:, 4] <= 1.5) & (S[:, 7] >= 0.3); print("would accept", ok.sum(), "of", len(S), "; of those moved > 8 cm:", (ok & (S[:, 6] > 8)).sum())
okb = np.zeros((nb, nb), int)
for r in S[ok]: okb[int(r[0]), int(r[1])] += 1
print(okb)
