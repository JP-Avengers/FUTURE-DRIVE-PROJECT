import os
import sys, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c, numpy as np
d = s2c.load(s2c.LAB); P = d["P_fix"]
R = P[:, :3, :3]; print("poses", P.shape, "max |R^T R - I|", float(np.abs(np.einsum("nij,nik->njk", R, R) - np.eye(3)).max()), "det min/max", float(np.linalg.det(R).min()), float(np.linalg.det(R).max()))
c = s2c.driftcurve(d, P); print("default", json.dumps(s2c.drift_score(c)), [(x["gap_s"], x["med_cm"]) for x in c], flush=True)
c = s2c.driftcurve(d, P, step=5, seed=1); print("seed1 step5", json.dumps(s2c.drift_score(c)), [(x["gap_s"], x["med_cm"]) for x in c], flush=True)
