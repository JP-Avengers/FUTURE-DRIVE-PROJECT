import sys, time, numpy as np, cv2, os, pickle, json
import pfeat as pf, s2c, open3d as o3d
d = s2c.load(s2c.LAB); P = d["P_fix"]; N = len(P); t = d["t"] - d["t"][0]
print("t of kf:", {k: round(float(t[k]),0) for k in (392, 600, 680, 904, 1032, 1072, 1344, 1440, 1448, 1600, 1784, 1872, 1880)})
E = pickle.load(open("cache/edges_lab.pkl","rb")); A = E["A"]
cnt = np.zeros(N, int)
for e in E["edges"]: cnt[e["i"]] += 1; cnt[e["j"]] += 1
print("feature loop edges per 100-kf block:", [int(cnt[a:a+100].sum()) for a in range(0, N, 100)])
w, h, fx, fy, cx, cy = d["K"]; u, v = np.meshgrid(np.arange(0, w, 2), np.arange(0, h, 2))
def cloud(ks, PP):
    pts = []
    for k in ks:
        z = s2c.depth(d, k)[::2, ::2]; m = (z > 0.3) & (z < 3.5); zz = z[m]
        pts.append(np.stack([(u[m]-cx)/fx*zz, (v[m]-cy)/fy*zz, zz], 1) @ PP[k][:3,:3].T + PP[k][:3,3])
    pc = o3d.geometry.PointCloud(); pc.points = o3d.utility.Vector3dVector(np.vstack(pts)); return pc
reg = o3d.pipelines.registration
for k, ref in ((1448, range(600, 1080, 4)), (1440, range(600, 1080, 4)), (1880, range(1100, 1400, 4)), (912, range(380, 500, 3)), (1784, range(1030, 1080, 2)), (1040, range(700, 760, 2))):
    tgt = cloud(ref, P).voxel_down_sample(0.03); tgt.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.12, max_nn=30))
    src = cloud([k], P).voxel_down_sample(0.03)
    for dist in (0.3, 0.15, 0.08):
        T = np.eye(4) if dist == 0.3 else r.transformation
        r = reg.registration_icp(src, tgt, dist, T, reg.TransformationEstimationPointToPlane(), reg.ICPConvergenceCriteria(max_iteration=50))
    T = r.transformation; c = np.asarray(src.points).mean(0); mv = T[:3,:3] @ c + T[:3,3] - c
    e0 = reg.evaluate_registration(src, tgt, 0.08, np.eye(4))
    print(f"kf {k} t={t[k]:.0f}s vs model of {ref.start}-{ref.stop}: ICP move at centroid {np.round(100*mv,1)} cm (|{100*np.linalg.norm(mv):.1f}|), rot {pf.rot_deg(T[:3,:3]):.2f} deg, fitness {e0.fitness:.2f}->{r.fitness:.2f}, rmse {100*e0.inlier_rmse:.1f}->{100*r.inlier_rmse:.1f} cm")
