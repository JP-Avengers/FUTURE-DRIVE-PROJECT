"""does the colour-refined pose agree better or worse with the phone depth?  python check_C.py <job> <C_dir>"""
import sys, os, json, numpy as np, cv2, open3d as o3d
import txu; import s2c
job, cdir = sys.argv[1:3]; d = s2c.load(job); P0, P1 = d["P_fix"], np.load(os.path.join(cdir, "poses.npy")); ks = json.load(open(os.path.join(cdir, "frames.json")))
m = o3d.io.read_triangle_mesh(d["mesh"]); rs = o3d.t.geometry.RaycastingScene(); rs.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m)); w, h, fx, fy, cx, cy = d["K"]
u, v = np.meshgrid(np.arange(w), np.arange(h)); dc = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones(u.shape)], -1).astype(np.float32); r = {0: [], 1: []}
for k in ks:
    ds = s2c.depth(d, k); ok = ds > 0.3
    for j, P in ((0, P0), (1, P1)):
        rays = np.concatenate([np.broadcast_to(P[k][:3, 3].astype(np.float32), dc.shape), dc @ P[k][:3, :3].T.astype(np.float32)], -1).astype(np.float32); z = rs.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        e = np.abs(z - ds)[ok & np.isfinite(z)]; r[j].append(float(np.median(e[e < 0.3])))
a, b = np.array(r[0]) * 100, np.array(r[1]) * 100
res = dict(frames=len(ks), depth_vs_mesh_cm_before=round(float(np.mean(a)), 3), depth_vs_mesh_cm_after=round(float(np.mean(b)), 3), frames_worse_pct=round(100 * float((b > a + 0.05).mean()), 1), frames_better_pct=round(100 * float((b < a - 0.05).mean()), 1))
json.dump(res, open(os.path.join(cdir, "check_C.json"), "w"), indent=1); print(json.dumps(res))
