"""Shared metrics (common/s2c.py) on the visible mesh of the bundle, before / after dropping the mirror's phantom faces.
The bundle's Visual mesh is in scene coordinates, so the keyframe poses are taken in scene coordinates too (vtc.cameras).  python shared_metrics.py <job> <out>"""
import os, sys, json, numpy as np, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c, vtc
job, out = sys.argv[1:3]; d = s2c.load(job); G = vtc.read_prims(vtc.usd_path(job)); cam = vtc.cameras(job); V, F, C = G["Visual"]; drop = np.load(os.path.join(out, "visual_drop.npy"))
res = {}
for name, f in (("before", F), ("after", F[~drop])):
    used = np.zeros(len(V), bool); used[f.ravel()] = True; idx = np.cumsum(used) - 1
    v2, f2 = V[used], idx[f]; m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v2.astype(np.float64)), o3d.utility.Vector3iVector(f2.astype(np.int32)))
    p = os.path.join(out, f"_visual_{name}.ply"); o3d.io.write_triangle_mesh(p, m)
    res[name] = dict(violation=s2c.violation_rate(d, (v2, f2), cam["T"]), components=s2c.components(p), triangles=int(len(f2))); os.remove(p)
json.dump(res, open(os.path.join(out, "shared_metrics.json"), "w"), indent=1); print(json.dumps(res, indent=1))
