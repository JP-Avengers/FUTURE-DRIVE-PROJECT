import sys, os, json, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, open3d as o3d, s2c
from scipy.spatial import cKDTree
def chamfer(a, b, n=200000, seed=0):
    A = np.asarray(o3d.io.read_triangle_mesh(a).vertices); B = np.asarray(o3d.io.read_triangle_mesh(b).vertices); r = np.random.default_rng(seed)
    As = A[r.permutation(len(A))[:n]]; Bs = B[r.permutation(len(B))[:n]]
    da = cKDTree(B).query(As)[0]; db = cKDTree(A).query(Bs)[0]
    return dict(a_to_b_med_mm=round(1000*float(np.median(da)),2), a_to_b_p99_cm=round(100*float(np.percentile(da,99)),2), b_to_a_med_mm=round(1000*float(np.median(db)),2), b_to_a_p99_cm=round(100*float(np.percentile(db,99)),2), b_to_a_gt5cm_pct=round(100*float((db>0.05).mean()),2))
def measure(d, ply, P, ref=None):
    r = dict(ply=ply); r.update(s2c.violation_rate(d, ply, P)); r["comp"] = s2c.components(ply)
    if ref: r["vs_ref"] = chamfer(ref, ply)
    return r
if __name__ == "__main__":
    job = s2c.LAB if sys.argv[1] == "lab" else s2c.CORRIDOR; d = s2c.load(job); ref = d["mesh"]; out = {}
    for p in sys.argv[3:]:
        t = time.time(); out[p] = measure(d, p, d["P_fix"], None if p == ref else ref); print(p, json.dumps(out[p]), f"{time.time()-t:.0f}s", flush=True)
    json.dump(out, open(sys.argv[2], "w"), indent=1)
