import sys, json, time, os
import numpy as np
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import open3d as o3d
R = r"<SCRATCH>/vt2/pose_features"
which = sys.argv[1]
job = s2c.LAB if which == "lab" else s2c.CORRIDOR
d = s2c.load(job)
Pn = np.load(os.path.join(R, "out_lab" if which == "lab" else "out_corridor", "poses.npy")); P0 = d["P_fix"]
out = {}
def stats(ply, P):
    m = o3d.io.read_triangle_mesh(ply); V = np.asarray(m.vertices)
    return dict(violation=s2c.violation_rate(d, ply, P), components=s2c.components(ply), vertices=len(V), area_m2=round(float(m.get_surface_area()), 2),
                bbox_min=[round(float(x), 2) for x in V.min(0)], bbox_max=[round(float(x), 2) for x in V.max(0)])
out["engine_stock_mesh"] = stats(d["mesh"], P0); print("stock", out["engine_stock_mesh"], flush=True)
t0 = time.time(); b = s2c.build_mesh(d, P0, f"build_{which}_base"); out["rebuilt_baseline"] = stats(b, P0); out["rebuilt_baseline"]["build_s"] = round(time.time() - t0, 1); print("rebuilt base", out["rebuilt_baseline"], flush=True)
t0 = time.time(); n = s2c.build_mesh(d, Pn, f"build_{which}_new"); out["rebuilt_new"] = stats(n, Pn); out["rebuilt_new"]["build_s"] = round(time.time() - t0, 1); print("rebuilt new", out["rebuilt_new"], flush=True)
theirs = os.path.join(R, "out_lab" if which == "lab" else "out_corridor", "build", "mesh_raw.ply")
out["their_new_mesh"] = stats(theirs, Pn); print("their new", out["their_new_mesh"], flush=True)
if which == "lab":
    Pd = np.load(os.path.join(R, "abl_dense_only", "poses.npy")); m = s2c.build_mesh(d, Pd, "build_lab_dense_only"); out["rebuilt_dense_only"] = stats(m, Pd); print("dense only", out["rebuilt_dense_only"], flush=True)
json.dump(out, open(f"v2_mesh_{which}.json", "w"), indent=1)
