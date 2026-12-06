import os
import sys, time, pickle, cProfile, pstats
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, pf_pairs as pp, pf_run as pr
d = s2c.load(s2c.LAB); F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); P = d["P_fix"]; t = d["t"]; Dall = pr.load_depths(d)
C = pp.candidates(F, P, t, stride=8); print(len(C))
t0 = time.time(); pr.eval_pairs(d, F, P, C[:600], Dall, threads=1); print("1 thread per pair ms", (time.time() - t0) / 600 * 1000)
t0 = time.time(); pr.eval_pairs(d, F, P, C[:600], Dall, threads=4); print("4 threads per pair ms", (time.time() - t0) / 600 * 1000)
cProfile.run("pr.eval_pairs(d, F, P, C[:300], Dall, threads=1)", "prof.out"); pstats.Stats("prof.out").sort_stats("cumtime").print_stats(14)
