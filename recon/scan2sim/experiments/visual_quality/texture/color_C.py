"""(C) Open3D colour map optimisation (Zhou & Koltun 2014): refines camera poses so the photos agree on the mesh vertices.
python color_C.py <job> <out> sel=<frames.json> [iters=30] [img=960] [subdiv=0] [mode=rigid|nonrigid] [vis=0.05] [depth=key|mesh]
writes mesh_c.ply (vertex colours, map frame) and poses.npy (all keyframes; the selected ones replaced by the refined pose)"""
import sys, os, json, time, numpy as np, cv2, open3d as o3d
import txu; import s2c
job, out = sys.argv[1:3]; kw = dict(a.split("=", 1) for a in sys.argv[3:]); IT, IMG, SUB, MODE = int(kw.get("iters", 30)), int(kw.get("img", 960)), int(kw.get("subdiv", 0)), kw.get("mode", "rigid")
os.makedirs(out, exist_ok=True); T = {}; t_all = time.time(); d = s2c.load(job); P = d["P_fix"]; ks = json.load(open(kw["sel"]))
t0 = time.time(); m = o3d.io.read_triangle_mesh(d["mesh"]); ids, cnt, _ = m.cluster_connected_triangles(); m.remove_triangles_by_mask(np.asarray(cnt)[np.asarray(ids)] < 200); m.remove_unreferenced_vertices()
if SUB: m = m.subdivide_midpoint(SUB)
m.compute_vertex_normals(); T["mesh"] = time.time() - t0; print("verts", len(m.vertices), flush=True)
t0 = time.time(); fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks]); ks = [k for k in ks if int(d["row"][k]) in fr]; T["read_video"] = time.time() - t0
t0 = time.time(); s = IMG / 1920.0; H = IMG * 3 // 4; rgbd, cams = [], []
rs = None
if kw.get("depth", "key") == "mesh":
    rs = o3d.t.geometry.RaycastingScene(); rs.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
for k in ks:
    im = cv2.resize(fr[int(d["row"][k])], (IMG, H), interpolation=cv2.INTER_AREA); fx, fy, cx, cy = d["Kfull"][k] * s
    if rs is None: dep = cv2.resize(cv2.imread(d["fr"]["depth"][k], cv2.IMREAD_UNCHANGED), (IMG, H), interpolation=cv2.INTER_NEAREST)
    else:
        rays = o3d.t.geometry.RaycastingScene.create_rays_pinhole(o3d.core.Tensor(np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])), o3d.core.Tensor(np.linalg.inv(P[k])), IMG, H)
        t = rs.cast_rays(rays)["t_hit"].numpy(); u, v = np.meshgrid(np.arange(IMG), np.arange(H)); zc = t / np.sqrt(((u - cx) / fx) ** 2 + ((v - cy) / fy) ** 2 + 1)
        dep = np.where(np.isfinite(zc), np.clip(zc * 1000, 0, 65535), 0).astype(np.uint16)
    rgbd.append(o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(np.ascontiguousarray(im)), o3d.geometry.Image(np.ascontiguousarray(dep)), depth_scale=1000.0, depth_trunc=4.5, convert_rgb_to_intensity=False))
    c = o3d.camera.PinholeCameraParameters(); c.intrinsic = o3d.camera.PinholeCameraIntrinsic(IMG, H, fx, fy, cx, cy); c.extrinsic = np.linalg.inv(P[k]); cams.append(c)
del fr; traj = o3d.camera.PinholeCameraTrajectory(); traj.parameters = cams; T["prep"] = time.time() - t0
t0 = time.time(); o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Debug)
if MODE == "rigid":
    opt = o3d.pipelines.color_map.RigidOptimizerOption(maximum_iteration=IT, depth_threshold_for_visibility_check=float(kw.get("vis", 0.05)), maximum_allowable_depth=4.5)
    m2, traj2 = o3d.pipelines.color_map.run_rigid_optimizer(m, rgbd, traj, opt)
else:
    opt = o3d.pipelines.color_map.NonRigidOptimizerOption(maximum_iteration=IT, depth_threshold_for_visibility_check=float(kw.get("vis", 0.05)), maximum_allowable_depth=4.5)
    m2, traj2 = o3d.pipelines.color_map.run_non_rigid_optimizer(m, rgbd, traj, opt)
T["optimise"] = time.time() - t0
P2 = P.copy(); dt, dr = [], []
for k, c in zip(ks, traj2.parameters):
    Pn = np.linalg.inv(c.extrinsic); dt.append(np.linalg.norm(Pn[:3, 3] - P[k][:3, 3])); R = Pn[:3, :3].T @ P[k][:3, :3]; dr.append(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))); P2[k] = Pn
np.save(os.path.join(out, "poses.npy"), P2); o3d.io.write_triangle_mesh(os.path.join(out, "mesh_c.ply"), m2); json.dump(ks, open(os.path.join(out, "frames.json"), "w"))
res = dict(mode=MODE, iters=IT, img=IMG, subdiv=SUB, frames=len(ks), verts=len(m.vertices), move_mm_median=round(1000 * float(np.median(dt)), 1), move_mm_p90=round(1000 * float(np.percentile(dt, 90)), 1),
           turn_deg_median=round(float(np.median(dr)), 3), turn_deg_p90=round(float(np.percentile(dr, 90)), 3), seconds={k: round(v, 1) for k, v in T.items()}, total_s=round(time.time() - t_all, 1), peak_mb=txu.peak_mb())
json.dump(res, open(os.path.join(out, "color_C.json"), "w"), indent=1); print(json.dumps(res))
