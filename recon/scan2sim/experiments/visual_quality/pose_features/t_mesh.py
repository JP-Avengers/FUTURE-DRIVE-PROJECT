import sys, time, numpy as np, os, json
import pfeat as pf, s2c
name, pfile, out = sys.argv[1], sys.argv[2], sys.argv[3]; job = s2c.LAB if name=="lab" else s2c.CORRIDOR
d = s2c.load(job); P = np.load(pfile); t0 = time.time(); ply = s2c.build_mesh(d, P, out); print("mesh %.0fs"%(time.time()-t0), flush=True)
res = dict(violation_new=s2c.violation_rate(d, ply, P), components_new=s2c.components(ply))
if "--base" in sys.argv: res.update(violation_base=s2c.violation_rate(d, d["mesh"], d["P_fix"]), components_base=s2c.components(d["mesh"]))
print(json.dumps(res, indent=1)); json.dump(res, open(os.path.join(out, "mesh_metrics.json"), "w"), indent=1)
ks = [int(k) for k in sys.argv[4].split(",")]
s2c.compare(d, [("baseline", d["mesh"], d["P_fix"]), ("pose_features", ply, P)], ks, os.path.join(out, "compare.png")); print("picture done %.0fs"%(time.time()-t0))
