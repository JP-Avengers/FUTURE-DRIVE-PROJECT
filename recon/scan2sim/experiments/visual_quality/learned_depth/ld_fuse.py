"""사진으로 만든 깊이로 방 전체 메쉬를 다시 합치기 — 빠르게(사용자: "1,2,3 다 하면 되지 않나").
python ld_fuse.py <작업> <출력 폴더> [--voxel=0.01] [--move=0.05] [--deg=5] [--limit=0]
 ① 필요한 사진만: 키프레임을 차례로 보며 앞에 고른 것에서 카메라가 move m 넘게 움직였거나 deg 도 넘게 돈 것만 고름(같은 곳을 겹쳐 본 것을 뺌).
 ② NPU · GPU 에서 모델을 함께 돌림(OpenVINO 비동기 큐 두 개 — 사진을 번갈아 넘김).
 ③ 겹쳐 돌리기: 영상에서 사진 꺼내기(스레드) → 모델(NPU · GPU) → LiDAR 에 맞추기 · 합치기(메인)가 동시에 돌아, 전체 시간 ≈ 가장 느린 한 단계.
 깊이 · 자세: 키프레임 줄 r 의 자세(바로잡은 것)와 깊이, 사진은 영상 프레임 r + VSHIFT(사진이 한 프레임 늦음 — one_frame · vision_depth 결과).
--lidar: 모델 깊이 대신 LiDAR 깊이로(합치기 코드 확인용).
결과: <출력>/mesh_ld.ply (정점 색) · timing.json (단계별 시간 · 고른 장수 · 맞춤 오차)."""
import sys, os, json, time, threading, queue
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, open3d as o3d, vtc, views, ld_common as L
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, out = a[:2]; opt = lambda k, d: float(next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d))
VOX, MOVE, DEG, LIMIT = opt("voxel", 0.01), opt("move", 0.05), opt("deg", 5), int(opt("limit", 0)); os.makedirs(out, exist_ok=True); T0 = time.time(); tm = {}
cam = vtc.cameras(job); VS = views.load(job, cam); rows = np.asarray(cam["row"]).astype(int)

# ① 고르기
sel, last = [], None
for k, r in enumerate(rows):
    if not os.path.exists(VS["depth"].format(r)): continue                                  # 깊이 그림이 빠진 줄(views.py: 14장)
    T = VS["T"][r]
    if last is not None:
        mv = np.linalg.norm(T[:3, 3] - last[:3, 3]); ang = np.degrees(np.arccos(np.clip((np.trace(last[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
        if mv < MOVE and ang < DEG: continue
    sel.append(int(r)); last = T
if LIMIT: sel = sel[:LIMIT]
tm["select"] = dict(keyframes=len(rows), chosen=len(sel), s=round(time.time() - T0, 1)); print(f"① 키프레임 {len(rows)} → 고름 {len(sel)} ({time.time() - T0:.1f}초)", flush=True)

# ② 모델 준비 (CACHE_DIR 로 두 번째부터 빠름)
t = time.time(); models = L.compile_models(("NPU", "GPU")); tm["compile_s"] = round(time.time() - t, 1); print(f"② 모델 준비 {[d for d, _ in models]} {time.time() - t:.1f}초", flush=True)

# ③ 겹쳐 돌리기
frames_q, done_q = queue.Queue(maxsize=64), queue.Queue(maxsize=64)
def decoder():
    CH = 40
    for i in range(0, len(sel), CH):
        part = sel[i:i + CH]; fr = vtc.read_frames_exact(VS["video"], [r + views.VSHIFT for r in part])
        for r in part:
            if r + views.VSHIFT in fr: frames_q.put((r, fr[r + views.VSHIFT]))
    frames_q.put(None)
import openvino as ov
qs = []
for d, cm in models:
    q = ov.AsyncInferQueue(cm); q.set_callback(lambda req, ud: done_q.put((ud[0], ud[1], req.get_output_tensor(0).data.squeeze().copy()))); qs.append(q)
def feeder():
    k = 0
    while True:
        it = frames_q.get()
        if it is None: break
        r, rgb = it; q = qs[k % len(qs)] if len(qs) == 1 else (qs[0] if k % 3 != 2 else qs[1]); k += 1      # NPU 가 GPU 보다 조금 빨라 2 : 1 로 나눔
        q.start_async({0: L.prep(rgb)}, (r, cv2.resize(rgb, (L.W, L.H), interpolation=cv2.INTER_AREA)))
    for q in qs: q.wait_all()
    done_q.put(None)
th1, th2 = threading.Thread(target=decoder, daemon=True), threading.Thread(target=feeder, daemon=True); t = time.time(); th1.start(); th2.start()
vol = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=VOX, sdf_trunc=4 * VOX, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
n, rels, t_int = 0, [], 0.0
while True:
    it = done_q.get()
    if it is None: break
    r, rgb, pred = it; lid = vtc.read_depth(VS["depth"].format(r)); cf = cv2.imread(VS["conf"].format(r), cv2.IMREAD_UNCHANGED)
    D, (aa, bb, npx, rel) = L.align(pred, lid, cf); rels.append(rel)
    if not np.isfinite(rel) or rel > 0.08 or npx < 500: continue                                     # LiDAR 와 잘 안 맞는 사진은 안 씀
    t1 = time.time(); fx, fy, cx, cy = VS["K"][r] * (L.W / 1920.0); intr = o3d.camera.PinholeCameraIntrinsic(L.W, L.H, fx, fy, cx, cy)
    if "--lidar" in sys.argv:                                                                       # 가려내기용: 같은 흐름에 LiDAR 깊이를 넣음(모델 깊이 대신) — 합치기 코드가 맞는지 확인
        sc_ = lid.shape[1] / 1920.0; fx, fy, cx, cy = VS["K"][r] * sc_; intr = o3d.camera.PinholeCameraIntrinsic(lid.shape[1], lid.shape[0], fx, fy, cx, cy); D = np.where(cf >= 2, lid, 0).astype(np.float32); rgb = cv2.resize(rgb, (lid.shape[1], lid.shape[0]), interpolation=cv2.INTER_AREA)
    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(np.ascontiguousarray(rgb)), o3d.geometry.Image(D), depth_scale=1.0, depth_trunc=4.0, convert_rgb_to_intensity=False)
    vol.integrate(rgbd, intr, np.linalg.inv(VS["T"][r])); t_int += time.time() - t1; n += 1
    if n % 100 == 0: print(f"   합침 {n}장 ({time.time() - t:.0f}초)", flush=True)
tm["stream"] = dict(fused=n, s=round(time.time() - t, 1), integrate_s=round(t_int, 1), align_rel_median=round(float(np.nanmedian(rels)), 4), dropped=int(len(rels) - n)); print(f"③ 꺼내기 · 모델 · 합치기(겹쳐서) {time.time() - t:.0f}초 · 합친 사진 {n} (합치기만 {t_int:.0f}초) · 맞춤 오차 가운데 {100 * np.nanmedian(rels):.1f}%", flush=True)
t = time.time(); mesh = vol.extract_triangle_mesh(); mesh.remove_degenerate_triangles(); o3d.io.write_triangle_mesh(os.path.join(out, "mesh_ld.ply"), mesh); tm["extract_s"] = round(time.time() - t, 1)
tm["total_s"] = round(time.time() - T0, 1); tm["faces"] = len(mesh.triangles); json.dump(tm, open(os.path.join(out, "timing.json"), "w"), indent=1); print(f"메쉬 면 {len(mesh.triangles)} · 뽑기 {time.time() - t:.0f}초 · 전체 {time.time() - T0:.0f}초")
