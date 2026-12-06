import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_run as pr, pf_refine as rf, pf_sync as ps
from scipy.spatial.transform import Rotation as Rot
job = sys.argv[1]; d = s2c.load(job); t = d["t"]; F = list(np.load(sys.argv[2], allow_pickle=True)["F"]); Dall = pr.load_depths(d); K = d["K"]; N = len(t); P = d["P_raw"]
w, v = ps.cam_velocity(d)
# convention check: keyframe-to-keyframe rotation from engine poses vs from odometry rows
od = d["odometry"]; r = d["row"]; k = 500; Re = P[k][:3, :3].T @ P[k + 1][:3, :3]; Ro = ps.S @ (Rot.from_quat(od[r[k], 5:9]).as_matrix().T @ Rot.from_quat(od[r[k + 1], 5:9]).as_matrix()) @ ps.S
print("convention check (deg, should be ~0):", np.degrees(np.linalg.norm(Rot.from_matrix(Re.T @ Ro).as_rotvec())), "| rot per row deg median", np.degrees(np.median(np.linalg.norm(w, axis=1))), "trans per row mm", 1000 * np.median(np.linalg.norm(v, axis=1)))
te = (P[k][:3, :3].T @ (P[k + 1][:3, 3] - P[k][:3, 3])); to = v[k] * (r[k + 1] - r[k]); print("  translation keyframe step (engine) vs velocity*rows:", te.round(3), to.round(3))
rng = np.random.default_rng(1); pairs = []
for gap in (2, 6):
    ks = [k for k in rng.permutation(N - gap) if F[k] is not None and F[k + gap] is not None and len(F[k]["xy"]) > 150 and len(F[k + gap]["xy"]) > 150][:200]; pairs += [(k, k + gap) for k in ks]
used = sorted(set(k for p in pairs for k in p))
def test(tau0, rho):
    Fs = [None] * N; Fc = ps.correct(d, [F[k] if k in set(used) else None for k in range(N)], Dall, tau0, rho, vel=(w, v)); out = {2: [], 6: []}
    R = pr.eval_pairs(d, Fc, P, pairs, Dall, guided=True, gate=0.25)
    for rr in R:
        if rr.get("ninl", 0) < 30: continue
        i, j = rr["i"], rr["j"]; T0 = pp.se3_inv(P[i]) @ P[j]; fi = dict(xy=rr["xyi"].astype(float), X=rr["Xi"].astype(float)); fj = dict(xy=rr["xyj"].astype(float), X=rr["Xj"].astype(float))
        T, H, st = rf.refine(rr["T"], fi, fj, d["Kfull"][i] * 0.5, d["Kfull"][j] * 0.5, Dall[i], Dall[j], K, use_dense=False, max_move=(0.5, 20.0))
        if T is None: continue
        dT = np.linalg.inv(T0) @ T; out[j - i].append((np.linalg.norm(dT[:3, 3]) * 100, np.degrees(np.linalg.norm(Rot.from_matrix(dT[:3, :3]).as_rotvec())), st["feat_px"]))
    s = f"tau0 {tau0:+.2f} rows, readout {rho:.2f} rows:"
    for g in (2, 6): a = np.array(out[g]); s += f"  gap{g}: n {len(a)} cm {np.median(a[:, 0]):.2f} deg {np.median(a[:, 1]):.3f} px {np.median(a[:, 2]):.2f} |"
    print(s, flush=True)
for tau0 in (0.0, 0.5, 1.0, 1.5, 2.0): test(tau0, 0.0)
for rho in (-0.6, -0.3, 0.3, 0.6, 0.9): test(float(sys.argv[3]) if len(sys.argv) > 3 else 1.0, rho)
