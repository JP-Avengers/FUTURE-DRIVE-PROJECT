import os
import sys, numpy as np, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
sys.path.insert(0, "."); import clean
tag = sys.argv[1]; job = {"lab": s2c.LAB, "cor": s2c.CORRIDOR}[tag]
m = o3d.io.read_triangle_mesh(job + "/build/mesh_raw.ply"); m.compute_vertex_normals(); V = np.asarray(m.vertices); N = np.asarray(m.vertex_normals)
f = clean.HeightField(V, N, "floor"); c = clean.CeilingLayers(V, N, f)
print("floor cells", f.n_cells, f.n_cells_raw, "ceil layers", c.n_layers, "cells", c.n_cells, "z hist", np.percentile(c.z, [0, 25, 50, 75, 100]) if len(c.z) else None)
hgt = V[:, 2] - f(V[:, :2]); dn = (N[:, 2] < -0.9) & (hgt >= 1.8); print("down-facing >=1.8m above floor:", dn.sum(), "of which within 8cm of a layer: %.1f %%" % (100 * c.near(V[dn]).mean()))
print("verts > 1.8 m above floor that are NOT down-facing-near-layer:", int(((hgt>=1.8)&~c.near(V)).sum()), "of", int((hgt>=1.8).sum()))
print("height above floor percentiles of all verts", np.percentile(hgt, [1, 50, 99, 99.9]))
