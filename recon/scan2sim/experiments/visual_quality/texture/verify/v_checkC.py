import os
"""verifier: phone depth against the mesh, before and after the C pose change (own version: per-frame median |mesh depth along z - phone depth|, all 200 changed frames)"""
import sys, json, numpy as np, open3d as o3d
sys.dont_write_bytecode = True; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
T = "<SCRATCH>/vt2/texture"; d = s2c.load(s2c.LAB); P0, P1 = d["P_fix"], np.load(T + "/C_lab_rigid/poses.npy"); ks = json.load(open(T + "/C_lab_rigid/frames.json"))
m = o3d.io.read_triangle_mesh(d["mesh"]); rs = o3d.t.geometry.RaycastingScene(); rs.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m)); w, h, fx, fy, cx, cy = d["K"]
u, v = np.meshgrid(np.arange(w), np.arange(h)); dc = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones(u.shape)], -1).astype(np.float32); r = {0: [], 1: []}
for k in ks:
    ds = s2c.depth(d, k); ok = ds > 0.3
    for j, P in ((0, P0), (1, P1)):
        rays = np.concatenate([np.broadcast_to(P[k][:3, 3].astype(np.float32), dc.shape), dc @ P[k][:3, :3].T.astype(np.float32)], -1).astype(np.float32); z = rs.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        e = np.abs(z - ds)[ok & np.isfinite(z)]; r[j].append(float(np.median(e[e < 0.3])))
a, b = np.array(r[0]) * 100, np.array(r[1]) * 100
print(dict(frames=len(ks), before_mean_cm=round(float(a.mean()), 3), after_mean_cm=round(float(b.mean()), 3), before_median_cm=round(float(np.median(a)), 3), after_median_cm=round(float(np.median(b)), 3), worse_pct=round(100 * float((b > a + 0.05).mean()), 1), better_pct=round(100 * float((b < a - 0.05).mean()), 1)))
