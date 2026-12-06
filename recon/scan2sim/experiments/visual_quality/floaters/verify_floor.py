import os
import sys, pickle, numpy as np, open3d as o3d
from scipy import ndimage
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
tag = sys.argv[1]; job = {"lab": s2c.LAB, "cor": s2c.CORRIDOR}[tag]
z = np.load(f"out_{tag}/floor.npz")
def fl(xy):
    f = np.clip((xy - z["lo"]) / z["g"], 0, np.array(z["grid_z"].shape) - 1.001)
    return ndimage.map_coordinates(z["grid_z"], [f[:, 0], f[:, 1]], order=1, mode="nearest")
m = o3d.io.read_triangle_mesh(job + "/build/mesh_raw.ply"); m.compute_vertex_normals()
V = np.asarray(m.vertices); N = np.asarray(m.vertex_normals)
up = N[:, 2] > 0.9; r = V[up, 2] - fl(V[up, :2])
print("cells used", len(z["cells_z"]), "grid z range", z["grid_z"].min(), z["grid_z"].max())
# plane fit to the floor cells
A = np.c_[z["cells_xy"], np.ones(len(z["cells_xy"]))]; c = np.linalg.lstsq(A, z["cells_z"], rcond=None)[0]
res = z["cells_z"] - A @ c
print("floor plane fit: slope", c[:2], "tilt deg", np.degrees(np.arctan(np.hypot(*c[:2]))), "rms residual cm", 100 * res.std(), "max |res| cm", 100 * np.abs(res).max())
print("floor cell z: min %.3f max %.3f" % (z["cells_z"].min(), z["cells_z"].max()))
for lo, hi in [(-9, -0.10), (-0.10, -0.05), (-0.05, -0.02), (-0.02, 0.02), (0.02, 0.05), (0.05, 0.08), (0.08, 0.2), (0.2, 9)]:
    print(f"up-facing verts with z-floor in [{lo},{hi}): {100*np.mean((r>=lo)&(r<hi)):.2f} %")
print("share of ALL vertices below floor-0.08:", 100 * np.mean(V[:, 2] - fl(V[:, :2]) < -0.08))
if tag == "lab":
    import json
    T = np.array(json.load(open(job + "/build/transform.json"))["T_input_to_scene"])
    g = np.load(job + "/build/ground.npz")
    xy = z["cells_xy"]; zz = z["cells_z"]; P = (T @ np.c_[xy, zz, np.ones(len(xy))].T).T[:, :3]
    gi = (P[:, :2] - g["lo"]) / g["cell"]; gh = ndimage.map_coordinates(g["grid"], [gi[:, 0], gi[:, 1]], order=1, mode="nearest")
    d = P[:, 2] - gh
    print("vs engine ground.npz (scene frame): mean %.3f cm, std %.2f cm, max |d| %.2f cm" % (100 * d.mean(), 100 * d.std(), 100 * np.abs(d).max()))
# ceiling
print("ceiling grid z range", np.load(f"out_{tag}/floor.npz")["grid_z"].shape)
w = pickle.load(open(f"walls_{tag}.pkl", "rb"))["walls"]
for p in w: print("wall plane: normal angle %.1f deg, area %.1f m2, verts %d" % (np.degrees(np.arctan2(p["n"][1], p["n"][0])), p["area_m2"], p["n_verts"]))
