import os
import sys, numpy as np, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
for job in (s2c.LAB, s2c.CORRIDOR):
    m = o3d.io.read_triangle_mesh(job + "/build/mesh_raw.ply")
    V = np.asarray(m.vertices); F = np.asarray(m.triangles)
    print(job[-12:], len(V), len(F), V.min(0), V.max(0))
    h, e = np.histogram(V[:, 2], bins=40)
    for a, b in zip(h, e): print(f"{b:6.2f} {a}")
    ids, cnt, area = m.cluster_connected_triangles(); cnt = np.asarray(cnt)
    print("pieces", len(cnt), "largest", np.sort(cnt)[-8:], "tri sum", cnt.sum())
    print("quantiles", np.percentile(cnt, [50, 90, 99]))
    d = s2c.load(job); print("cam z range", d["P_fix"][:, 2, 3].min(), d["P_fix"][:, 2, 3].max())
