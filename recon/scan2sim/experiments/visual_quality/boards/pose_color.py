"""사진용 카메라 자세 바로잡기 — 사진끼리 색이 맞도록(Open3D 색 맞춤 최적화, Zhou & Koltun 2014 의 rigid 판).
python pose_color.py <작업> <결과.npy> [--every=6] [--iters=60] [--w=640]
pose_photo/RESULT.md: 깊이와 자세는 서로 맞고, 색 사진만 그 자세와 몇 cm 어긋나 있다(바닥 사진 4.2 cm vs 깊이 1.3 cm).
 → 자세 자체는 그대로 두고, '사진을 읽을 때만' 쓰는 자세를 따로 푼다.
 1) 키프레임 every 장마다 하나(키프레임 번호 % every == 0): 영상 프레임(w × 3/4 w) + 그 키프레임 LiDAR 깊이(같은 크기로 키움).
 2) 엔진 메쉬(Visual) 정점을 그 사진들에 비춰 보이는 정점의 색이 사진끼리 같아지도록 사진마다 자세(회전 + 이동)를 풂.
 3) 안 쓴 키프레임은 앞뒤로 푼 사진의 고침(세계 좌표에서 T_new · T_old⁻¹)을 시각으로 이어 붙임(이동은 선형, 회전은 slerp).
결과: 키프레임 전부의 사진용 자세(씬 좌표, 카메라 광학 → 씬) N × 4 × 4. vt_color.py --poses= · vt_photobake.py 가 사진을 읽을 때만 씀(깊이 검사는 원래 자세)."""
import sys, os, json, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes"))
import numpy as np, cv2, vtc, views, open3d as o3d
from scipy.spatial.transform import Rotation, Slerp
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, dst = a[:2]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
EVERY, ITERS, W = int(opt("every", 6)), int(opt("iters", 60)), int(opt("w", 640)); H = W * 3 // 4; t0 = time.time()
cam = vtc.cameras(job); T = cam["T"]; rows = np.asarray(cam["row"]).astype(int); N = len(T); w0, h0, fx, fy, cx, cy = cam["K"]; s = W / w0
K = (s * fx, s * fy, (cx + 0.5) * s - 0.5, (cy + 0.5) * s - 0.5)
G = vtc.read_prims(vtc.usd_path(job)); V, F, _ = G["Visual"]
CH = opt("checker", "")                                                                                  # 검사용: 1 m 바둑판의 한쪽 칸 면만으로 풂(--checker=even|odd) → 다른 쪽 칸에서 vt_color --checker 로 잼
if CH: c3 = np.floor(V[F].mean(1)[:, :2]).astype(int).sum(1) % 2; F = F[c3 == (0 if CH == "even" else 1)]
mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V.astype(np.float64)), o3d.utility.Vector3iVector(F.astype(np.int32))); mesh.remove_unreferenced_vertices()
KF = list(range(0, N, EVERY)); fr = vtc.read_frames_exact(cam["video"], [rows[k] + views.VSHIFT for k in KF]); print(f"프레임 {len(fr)}장 읽음 ({time.time() - t0:.0f}초)", flush=True)
rgbd, traj, used = [], o3d.camera.PinholeCameraTrajectory(), []; params = []
for k in KF:
    img = fr.get(int(rows[k]) + views.VSHIFT)
    if img is None: continue
    col = np.ascontiguousarray(cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)); D = vtc.read_depth(cam["depth"][k]); D = cv2.resize(D, (W, H), interpolation=cv2.INTER_NEAREST).astype(np.float32)
    rgbd.append(o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(col), o3d.geometry.Image(D), depth_scale=1.0, depth_trunc=6.0, convert_rgb_to_intensity=False))
    p = o3d.camera.PinholeCameraParameters(); p.intrinsic = o3d.camera.PinholeCameraIntrinsic(W, H, *K); p.extrinsic = np.linalg.inv(T[k]); params.append(p); used.append(k)
del fr; traj.parameters = params
op = o3d.pipelines.color_map.RigidOptimizerOption(maximum_iteration=ITERS, maximum_allowable_depth=6.0, depth_threshold_for_visibility_check=0.03, depth_threshold_for_discontinuity_check=0.1,
                                                  half_dilation_kernel_size_for_discontinuity_map=3, image_boundary_margin=int(0.03 * W), invisible_vertex_color_knn=3)
t1 = time.time()
with o3d.utility.VerbosityContextManager(o3d.utility.VerbosityLevel.Info): _, tr = o3d.pipelines.color_map.run_rigid_optimizer(mesh, rgbd, traj, op)
Tn = {k: np.linalg.inv(np.asarray(p.extrinsic)) for k, p in zip(used, tr.parameters)}; print(f"최적화 {len(used)}장 · {ITERS}번 ({time.time() - t1:.0f}초)", flush=True)
# 고침(세계 좌표) → 모든 키프레임에 시각으로 이어 붙임
D = {k: Tn[k] @ np.linalg.inv(T[k]) for k in used}; ks = np.array(used); ts = np.asarray(cam["t"], float)
mv = np.array([np.linalg.norm(Tn[k][:3, 3] - T[k][:3, 3]) for k in used]); ang = np.array([np.degrees(Rotation.from_matrix(D[k][:3, :3]).magnitude()) for k in used])
print(f"카메라 자리 옮김 가운데 {100 * np.median(mv):.1f} cm (90 % {100 * np.percentile(mv, 90):.1f}) · 회전 가운데 {np.median(ang):.2f}° (90 % {np.percentile(ang, 90):.2f})", flush=True)
sl = Slerp(ts[ks], Rotation.from_matrix(np.stack([D[k][:3, :3] for k in used]))); tt = np.clip(ts, ts[ks].min(), ts[ks].max())
Rr = sl(tt).as_matrix(); tr_ = np.stack([np.interp(tt, ts[ks], np.array([D[k][c, 3] for k in used])) for c in range(3)], 1)
out = np.empty_like(T)
for i in range(N):
    Di = np.eye(4); Di[:3, :3] = Rr[i]; Di[:3, 3] = tr_[i]; out[i] = Di @ T[i]
for k in used: out[k] = Tn[k]
np.save(dst, out); json.dump(dict(frames=len(used), every=EVERY, iters=ITERS, move_cm_median=round(100 * float(np.median(mv)), 2), rot_deg_median=round(float(np.median(ang)), 3), s=round(time.time() - t0, 1)),
                            open(dst[:-4] + ".json", "w"), indent=1)
print(f"저장 {dst} · {time.time() - t0:.0f}초", flush=True)
