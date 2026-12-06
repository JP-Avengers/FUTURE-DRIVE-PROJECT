import sys, time, numpy as np, pickle
from fraglib import *
job, out = sys.argv[1], sys.argv[2]; max_s = float(sys.argv[3]); npairs = int(sys.argv[4]); os.makedirs(out, exist_ok=True)
t0 = time.time(); d = s2c.load(job); F = Frames(d); P = d["P_fix"]
segs, jumps = cut_fragments(d, max_s); t = d["t"]
cf = os.path.join(out, "clouds.pkl")
if os.path.exists(cf):
    raw = pickle.load(open(cf, "rb")); pcs = []
    for X, C, N in raw:
        p = o3d.geometry.PointCloud(); p.points = o3d.utility.Vector3dVector(X); p.colors = o3d.utility.Vector3dVector(C); p.normals = o3d.utility.Vector3dVector(N); pcs.append(p)
else:
    pcs = [frag_cloud(F, P, s) for s in segs]; pickle.dump([(np.asarray(p.points), np.asarray(p.colors), np.asarray(p.normals)) for p in pcs], open(cf, "wb"))
print("fragments", len(segs), "clouds", round(time.time() - t0, 1))
keys = [set(vox_keys(p).tolist()) for p in pcs]; n = len(pcs); cand = []
for i in range(n):
    for j in range(i + 2, n):
        ov = len(keys[i] & keys[j]) / max(1, min(len(keys[i]), len(keys[j])))
        if ov > 0.25: cand.append((i, j, ov))
print("candidates", len(cand)); rng = np.random.default_rng(0)
if npairs < len(cand): cand = [cand[k] for k in sorted(rng.permutation(len(cand))[:npairs])]
res = []; t1 = time.time()
for i, j, ov in cand:
    ta = time.time(); r = register_pair(pcs[j], pcs[i]); r.update(i=i, j=j, ov=ov, sec=time.time() - ta)
    if r["ok"]:
        r["res0"], r["np0"] = frag_resid(F, P, segs[i], segs[j]); r["res1"], r["np1"] = frag_resid(F, P, segs[i], segs[j], None, r["T"]); r["resg"], _ = frag_resid(F, P, segs[i], segs[j], None, r["T_geo"])
        c = r["c"]; r["shift_cm"] = 100 * float(np.linalg.norm(r["T"][:3, :3] @ c + r["T"][:3, 3] - c)); r["ang"] = T_angle_deg(r["T"])
        f = lambda x: "  -  " if x is None else f"{100*x:5.1f}"
        print(f"{i:3d}-{j:3d} gap {t[segs[j][0]]-t[segs[i][0]]:5.0f}s ov {ov:.2f} {r['which']:6s} fit0 {r['fit0']:.2f} fitA {r['fit_arkit']:.2f} fitG {r['fit_global']:.2f} fit {r['fit']:.2f} rmse {100*r['rmse']:.1f} shift {r['shift_cm']:5.1f}cm {r['ang']:4.1f}deg lam {r['lam'][0]:.2f} {r['lam'][1]:.2f} | resid {f(r['res0'])} -> geo {f(r['resg'])} col {f(r['res1'])} ({r['np1']}) gl_shift {r['global_shift_cm']:.0f}cm {r['sec']:.1f}s", flush=True)
    res.append(r)
print("registration", round(time.time() - t1, 1)); pickle.dump(dict(res=res, segs=segs), open(os.path.join(out, "pairs.pkl"), "wb"))
