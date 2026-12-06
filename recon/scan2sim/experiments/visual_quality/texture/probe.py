import os
import sys, time, numpy as np, open3d as o3d
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c, vtc
d = s2c.load(s2c.LAB)
m = o3d.io.read_triangle_mesh(d["mesh"]); print("mesh_raw", len(m.vertices), len(m.triangles), m.get_min_bound(), m.get_max_bound(), "area", m.get_surface_area())
G = vtc.read_prims(vtc.usd_path(s2c.LAB))
for k, (v, f, c) in G.items(): print(k, len(v), len(f), v.min(0), v.max(0), c is not None)
print("T_scene", d["T_scene"]); print("K", d["K"], "Kfull", d["Kfull"][:3], "rows", d["row"][:5], len(d["odometry"]))
print(o3d.t.geometry.TriangleMesh.compute_uvatlas.__doc__); print(o3d.t.geometry.TriangleMesh.project_images_to_albedo.__doc__)
print(o3d.pipelines.color_map.run_rigid_optimizer.__doc__); print(o3d.pipelines.color_map.RigidOptimizerOption.__doc__); print(o3d.pipelines.color_map.RigidOptimizerOption())
try:
    import psutil; print("psutil", psutil.__version__)
except Exception as e: print("no psutil")
