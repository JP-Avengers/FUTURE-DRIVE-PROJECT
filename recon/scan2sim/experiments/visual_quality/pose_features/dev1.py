import os
import sys, time, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp
d = s2c.load(s2c.LAB); F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); P = d["P_fix"]; t = d["t"]
t0 = time.time(); C = pp.candidates(F, P, t, stride=4); print("candidates (stride 4)", len(C), time.time() - t0)
Call = pp.candidates(F, P, t, stride=1); print("candidates (stride 1)", len(Call))
rng = np.random.default_rng(0); sel = [C[i] for i in rng.permutation(len(C))[:400]]; res = []; t0 = time.time()
for i, j in sel:
    ia, ib = pp.match(F[i], F[j]); r = dict(i=i, j=j, nm=len(ia))
    if len(ia) >= 8:
        T, inl = pp.ransac(F[j]["X"][ib], F[i]["X"][ia], rng=rng)     # T: j-cam -> i-cam
        if T is not None:
            r["ninl"] = int(inl.sum()); Tp = pp.se3_inv(P[i]) @ P[j]; dT = pp.se3_inv(Tp) @ T
            r["dt_cm"] = float(np.linalg.norm(dT[:3, 3]) * 100); r["dang"] = float(pp.rot_angle_deg(dT[:3, :3]))
            r["hull"] = min(pp.hull_frac(F[i]["xy"][ia][inl]), pp.hull_frac(F[j]["xy"][ib][inl]))
            r.update(pp.dense_check(s2c.depth(d, j), s2c.depth(d, i), T, d["K"]))
            pr = pp.dense_check(s2c.depth(d, j), s2c.depth(d, i), Tp, d["K"]); r["med_prior"] = pr["med"]; r["agree_prior"] = pr["agree"]
    res.append(r)
print("time per pair", (time.time() - t0) / len(sel))
nm = np.array([r["nm"] for r in res]); ni = np.array([r.get("ninl", 0) for r in res]); print("matches pct", np.percentile(nm, [10, 50, 90]), "inliers pct", np.percentile(ni, [10, 50, 75, 90, 99]))
for th in (8, 12, 20, 30): print("ninl>=", th, (ni >= th).sum())
good = [r for r in res if r.get("ninl", 0) >= 12]
for r in sorted(good, key=lambda r: -r["ninl"])[:60]: print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()})
json.dump(res, open("dev1.json", "w"))
