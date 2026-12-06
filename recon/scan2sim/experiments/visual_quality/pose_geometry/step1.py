import sys, time, numpy as np, pickle
from fraglib import *
job = sys.argv[1]; max_s = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
t0 = time.time(); d = s2c.load(job); F = Frames(d); print("load", round(time.time() - t0, 1))
segs, jumps = cut_fragments(d, max_s); t = d["t"]
print("fragments", len(segs), "jumps", len(jumps), np.round(jumps - t[0], 1)[:40]); L = [len(s) for s in segs]; print("kf per fragment min/med/max", min(L), np.median(L), max(L), "dur med", np.median([t[s[-1]] - t[s[0]] for s in segs]))
t1 = time.time(); pcs = [frag_cloud(F, d["P_fix"], s) for s in segs]; print("clouds", round(time.time() - t1, 1), "pts med", np.median([len(p.points) for p in pcs]))
keys = [set(vox_keys(p).tolist()) for p in pcs]; n = len(pcs); ov = np.zeros((n, n))
for i in range(n):
    for j in range(i + 1, n): ov[i, j] = ov[j, i] = len(keys[i] & keys[j]) / max(1, min(len(keys[i]), len(keys[j])))
iu = np.triu_indices(n, 2)
for th in (0.15, 0.25, 0.35, 0.5): print("pairs with overlap >", th, int((ov[iu] > th).sum()))
