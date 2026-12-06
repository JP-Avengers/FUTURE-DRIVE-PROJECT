import os
import sys, json, numpy as np, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
tag = sys.argv[1]; job = {"lab": s2c.LAB, "cor": s2c.CORRIDOR}[tag]
F = "<SCRATCH>/vt2/floaters/out_" + tag
d = s2c.load(job); P = d["P_fix"]; base = job + "/build/mesh_raw.ply"
# pose sanity
R = P[:, :3, :3]; print("rot orth err", np.abs(R @ R.transpose(0, 2, 1) - np.eye(3)).max(), "det", np.linalg.det(R).min(), np.linalg.det(R).max())
print("cam z range", P[:, 2, 3].min(), P[:, 2, 3].max(), "step med/max", np.median(np.linalg.norm(np.diff(P[:, :3, 3], axis=0), axis=1)), np.linalg.norm(np.diff(P[:, :3, 3], axis=0), axis=1).max())
mb = o3d.io.read_triangle_mesh(base); mc = o3d.io.read_triangle_mesh(F + "/clean.ply"); mr = o3d.io.read_triangle_mesh(F + "/removed.ply"); mv = o3d.io.read_triangle_mesh(F + "/review.ply")
print("tris base/clean/removed/review", len(mb.triangles), len(mc.triangles), len(mr.triangles), len(mv.triangles), "sum clean+removed", len(mc.triangles) + len(mr.triangles))
print("deleted tri pct", 100 * len(mr.triangles) / len(mb.triangles))
# clean vertices subset of base?
from scipy.spatial import cKDTree
tb = cKDTree(np.asarray(mb.vertices)); dd, _ = tb.query(np.asarray(mc.vertices)[::20]); print("clean verts max dist to base", dd.max())
dd, _ = tb.query(np.asarray(mr.vertices)); print("removed verts max dist to base", dd.max())
for name, m in [("base", base), ("clean", F + "/clean.ply")]:
    print(name, s2c.components(m))
    for kw in [dict(seed=0), dict(seed=1), dict(seed=2, every=5), dict(seed=1, margin=0.10)]:
        print(name, kw, s2c.violation_rate(d, m, P, **kw), flush=True)
