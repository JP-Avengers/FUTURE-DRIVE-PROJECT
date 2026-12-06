"""Lower bound: for each long-gap keyframe pair the metric uses, align just those two frames to each other (pairwise ICP on the two depth images) and
re-measure. No global pose set can beat this per pair, so the bin medians show how much of the metric is pose error at all."""
import sys, pickle, numpy as np, cv2
from fraglib import *
import reglib as rl
d = s2c.load(s2c.LAB); F = Frames(d); P = d["P_fix"]; t = d["t"]; MP = pickle.load(open("dev8/metric_pairs.pkl", "rb"))
def kcloud(k):
    p = frag_cloud(F, P, np.array([k]), vox=0.02, step=1); return rl.Cloud(np.asarray(p.points), np.asarray(p.normals))
cache = {}
def gc(k):
    if k not in cache: cache[k] = kcloud(k)
    return cache[k]
for b, r in MP.items():
    if b[0] < 60: continue
    e0, e1, sh = [], [], []
    for e, ka, kb in r:
        a = rl.icp_prior(gc(ka), gc(kb), np.eye(4), [(0.15, 8), (0.06, 10), (0.03, 10)], prior_sig=(0.10, 2.0, 1.0), unit=0.04)
        if a is None: e0.append(e); e1.append(e); continue
        T = a[0]; en = kf_resid(F, T @ P[ka], P[kb], ka, kb, grid=8); e0.append(e); e1.append(min(e, en) if en is not None else e); c = a[1][2]["c"]; sh.append(np.linalg.norm(T[:3, :3] @ c + T[:3, 3] - c))
    print(b, "pairs", len(r), "median before", round(100 * np.median(e0), 2), "oracle pairwise", round(100 * np.median(e1), 2), "p90", round(100 * np.percentile(e0, 90), 1), round(100 * np.percentile(e1, 90), 1), "shift med cm", round(100 * np.median(sh), 1), "p90", round(100 * np.percentile(sh, 90), 1), flush=True)
