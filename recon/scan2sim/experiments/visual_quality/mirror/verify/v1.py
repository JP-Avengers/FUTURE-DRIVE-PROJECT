import sys, os, json, numpy as np, hashlib
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c, open3d as o3d
M = r"<SCRATCH>/vt2/mirror"
# A. rerun == saved?
a = np.load(M + "/out_lab/visual_drop.npy"); b = np.load(M + "/verify/out_lab/visual_drop.npy")
print("drop saved", int(a.sum()), "rerun", int(b.sum()), "identical", bool((a == b).all()), "faces", len(a))
ra = json.load(open(M + "/out_lab/result.json")); rb = json.load(open(M + "/verify/out_lab/result.json"))
def strip(r): return [{k: v for k, v in x.items()} for x in r["regions"]]
print("regions identical", strip(ra) == strip(rb), "fixes identical", json.dumps(ra["fixes"]) == json.dumps(rb["fixes"]))
sa = np.load(M + "/out_lab/sheet_000.npz"); sb = np.load(M + "/verify/out_lab/sheet_000.npz"); print("sheet verts identical", np.allclose(sa["v"], sb["v"]))
print(sa["v"])
h = lambda p: hashlib.md5(open(p, "rb").read()).hexdigest()
print("sheet jpg same", h(M + "/out_lab/sheet_000.jpg") == h(M + "/verify/out_lab/sheet_000.jpg"), "backdrop same", all(np.array_equal(np.load(M + "/out_lab/backdrop.npz")[k], np.load(M + "/verify/out_lab/backdrop.npz")[k]) for k in "vfc"))
# B. shared metrics from the SAVED mesh_fixed.ply
d = s2c.load(s2c.LAB)
for name, ply in (("before", d["mesh"]), ("after_saved", M + "/out_lab/mesh_fixed.ply")):
    r = dict(viol=s2c.violation_rate(d, ply, d["P_fix"]), viol_seed1=s2c.violation_rate(d, ply, d["P_fix"], seed=1), viol_all=s2c.violation_rate(d, ply, d["P_fix"], n_vert=10**8), comp=s2c.components(ply))
    print(name, json.dumps(r), flush=True)
# is mesh_fixed really mesh_raw minus the dropped faces, vertices untouched?
m0 = o3d.io.read_triangle_mesh(d["mesh"]); m1 = o3d.io.read_triangle_mesh(M + "/out_lab/mesh_fixed.ply")
F0 = np.asarray(m0.triangles); V0 = np.asarray(m0.vertices); F1 = np.asarray(m1.triangles); V1 = np.asarray(m1.vertices)
print("faces", len(F0), "->", len(F1), "diff", len(F0) - len(F1))
kept = V0[F0[~a]]; print("kept face coords equal", np.allclose(kept, V1[F1]))
