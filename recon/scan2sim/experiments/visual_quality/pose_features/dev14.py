import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr, pf_eval as pe, pf_refine as rf
from scipy.spatial.transform import Rotation as Rot
d = s2c.load(s2c.LAB); t = d["t"]; F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); Dall = pr.load_depths(d); K = d["K"]; N = len(t); P = d["P_raw"]
Kc = np.array([K[2], K[3], K[4] + 0.5, K[5] + 0.5]) * 3.75 - np.array([0, 0, 0.5, 0.5])       # constant intrinsics at 960x720
rng = np.random.default_rng(1)
def dev(T, T0):
    dT = np.linalg.inv(T0) @ T; return np.linalg.norm(dT[:3, 3]) * 100, np.degrees(np.linalg.norm(Rot.from_matrix(dT[:3, :3]).as_rotvec()))
for gap in (2, 6):
    ks = [k for k in rng.permutation(N - gap) if F[k] is not None and F[k + gap] is not None and len(F[k]["xy"]) > 150 and len(F[k + gap]["xy"]) > 150][:250]
    R = pr.eval_pairs(d, F, P, [(k, k + gap) for k in ks], Dall, guided=True, gate=0.25); R = [r for r in R if r.get("ninl", 0) >= 30]; res = {}
    def add(name, T, T0):
        if T is not None: res.setdefault(name, []).append(dev(T, T0))
    for r in R:
        i, j = r["i"], r["j"]; T0 = pp.se3_inv(P[i]) @ P[j]; fi = dict(xy=r["xyi"].astype(float), X=r["Xi"].astype(float)); fj = dict(xy=r["xyj"].astype(float), X=r["Xj"].astype(float))
        add("kabsch", r["T"], T0)
        for name, kw in (("feat perK", dict(use_dense=False)), ("feat constK", dict(use_dense=False, constK=True)), ("dense", dict(use_feat=False)), ("both perK", {}), ("both neff100", dict(n_eff=100.0)), ("both s_px 1", dict(s_px=1.0)), ("both neff1000", dict(n_eff=1000.0))):
            ck = kw.pop("constK", False); Ki, Kj = (Kc, Kc) if ck else (d["Kfull"][i] * 0.5, d["Kfull"][j] * 0.5)
            fi2, fj2 = fi, fj
            if ck:   # re-lift the 3D points with the constant intrinsics
                def relift(f, Kold): 
                    z = f["X"][:, 2]; return dict(xy=f["xy"], X=np.stack([(f["xy"][:, 0] - Kc[2]) / Kc[0] * z, (f["xy"][:, 1] - Kc[3]) / Kc[1] * z, z], 1))
                fi2, fj2 = relift(fi, None), relift(fj, None)
            T, H, st = rf.refine(r["T"], fi2, fj2, Ki, Kj, Dall[i], Dall[j], K, max_move=(0.5, 20.0), **kw); add(name, T, T0)
            if name == "feat perK" and T is not None: res.setdefault("px", []).append((st["feat_px"], 0))
    print(f"gap {gap}: {len(R)} pairs (>=30 inliers). deviation from ARKit, median / p90  [cm, deg]")
    for name, v in res.items(): v = np.array(v); print(f"   {name:14s} n {len(v)}  cm {np.median(v[:, 0]):.2f} / {np.percentile(v[:, 0], 90):.2f}   deg {np.median(v[:, 1]):.2f} / {np.percentile(v[:, 1], 90):.2f}")
