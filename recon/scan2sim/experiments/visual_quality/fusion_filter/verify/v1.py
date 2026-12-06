import os
import sys, json, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, s2c
FF = "<SCRATCH>/vt2/fusion_filter/"
d = s2c.load(s2c.LAB); P = d["P_fix"]
R = P[:, :3, :3]; det = np.linalg.det(R); orth = np.abs(np.einsum('nij,nkj->nik', R, R) - np.eye(3)).max()
print("poses", P.shape, "det range", det.min(), det.max(), "orth err", orth)
tr = P[:, :3, 3]; step = np.linalg.norm(np.diff(tr, axis=0), axis=1)
print("cam height y range", tr[:,1].min(), tr[:,1].max(), "z", tr[:,2].min(), tr[:,2].max(), "x", tr[:,0].min(), tr[:,0].max())
print("step median/p99/max", np.median(step), np.percentile(step, 99), step.max(), "n>0.3m", int((step>0.3).sum()))
print("P_fix==P_raw?", np.abs(P - d["P_raw"]).max())
meshes = {"engine": d["mesh"], "w0": FF+"full_off/mesh_w0.ply", "w3": FF+"full_off/mesh_w3.ply", "w8": FF+"full_off/mesh_w8.ply", "engine_nosmall": FF+"engine_nosmall.ply"}
print("engine mesh path", d["mesh"])
out = {}
for n, p in meshes.items():
    r = {}
    for lab, kw in [("default", {}), ("seed1", dict(seed=1)), ("every5", dict(every=5))]:
        t = time.time(); r[lab] = s2c.violation_rate(d, p, P, **kw)["violated_pct"]
    r["comp"] = s2c.components(p); out[n] = r; print(n, json.dumps(r), flush=True)
json.dump(out, open("v1.json", "w"), indent=1)
