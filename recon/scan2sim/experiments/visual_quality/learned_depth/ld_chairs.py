"""사진으로 만든 깊이를 의자 다리 자리에만: 좌석 밑 공간(의자마다 상자)만 모델 깊이로 촘촘히 다시 합쳐 덧붙이고, 나머지 메쉬는 그대로.
python ld_chairs.py <작업> <vt 출력(바탕)> <새 출력> [--chair=6,..] [--voxel=0.005] [--fig=<폴더>]
사용자: "전부 다 적용하면 안 되고, 의자 다리 같은 곳에만 적용해야지." — 방 전체를 모델 깊이로 합쳤더니(ld_fuse.py) 벽 · 책상까지 겹겹이 찢어졌다
(모델 깊이는 사진마다 몇 cm 씩 달라 넓은 면을 1 cm 로 합치면 층이 생김). 의자 밑의 작은 상자만, 그 의자를 한 번에 가장 오래 본 구간의 사진만 쓰면 어긋남이 작다.
 1) 의자마다 상자 = 좌석 둘레 + 여유, 높이 바닥 위 1 cm ~ 좌석 밑 + 3 cm. 사진 = 그 의자를 가장 오래 본 한 구간(지나간 회차)에서 최대 120장.
 2) 사진마다 모델 깊이를 LiDAR 에 맞추되, 그 의자 둘레(상자 + 30 cm) 의 LiDAR 화소로만 맞춤 → 그 자리에서 1 cm 안팎.
 3) 모델 깊이 화소 가운데 3D 로 상자 안에 드는 것만 남겨 voxel(기본 5 mm) 칸에 합침 → 상자 안 메쉬를 뽑아 작은 부스러기는 빼고 덧붙임(extra_NNN.npz, 정점 색 = 사진 색).
있던 메쉬는 지우지 않는다."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, open3d as o3d, vtc, views, ld_common as L
from depth_legs import chair_frames
from leg_votes import find_chairs, load_mesh, VW, VH
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
VOX = float(opt("voxel", 0.005)); want = [int(x) for x in opt("chair", "").split(",") if x]; fig = opt("fig", None); t0 = time.time()
M = load_mesh(job, src); zf = M["zf"]; cam = vtc.cameras(job); VS = views.load(job, cam); chairs = [c for c in find_chairs(M) if not want or c["id"] in want]
dev, cm = L.compile_models(("NPU",))[0]; ev, ef, ec, base, made = [], [], [], 0, []


def backproject(D, K, T):
    h, w = D.shape; fx, fy, cx, cy = K; jj, ii = np.mgrid[0:h, 0:w]; z = D
    X = np.stack([(ii - cx) * z / fx, (jj - cy) * z / fy, z], -1).reshape(-1, 3); return X @ T[:3, :3].T + T[:3, 3]


for ch in chairs:
    lo = np.array(ch["box_min"], float); hi = np.array(ch["box_max"], float); lo[2] = zf + 0.01; hi[2] = zf + ch["seat_z"] + 0.03
    passes = chair_frames(VS, ch, every=1)
    if not passes: continue
    best = max(passes, key=len); fr = best[:: max(len(best) // 120, 1)]; fr = [r for r in fr if os.path.exists(VS["depth"].format(r))]
    imgs = vtc.read_frames_exact(VS["video"], [r + views.VSHIFT for r in fr])
    vol = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=VOX, sdf_trunc=4 * VOX, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8); n, rels = 0, []
    for r in fr:
        if r + views.VSHIFT not in imgs: continue
        rgb = imgs[r + views.VSHIFT]; pred = cm(L.prep(rgb))[0].squeeze(); lid = vtc.read_depth(VS["depth"].format(r)); cf = cv2.imread(VS["conf"].format(r), cv2.IMREAD_UNCHANGED); T = VS["T"][r]
        Kl = VS["K"][r] * (lid.shape[1] / 1920.0); Pl = backproject(lid, Kl, T).reshape(lid.shape + (3,)); near = ((Pl >= lo - 0.3) & (Pl <= hi + 0.3)).all(-1) & (lid > 0)       # 의자 둘레의 LiDAR 화소만
        if near.sum() < 300: continue
        D, (aa, bb, npx, rel) = L.align(pred, np.where(near, lid, 0).astype(np.float32), cf); rels.append(rel)
        if not np.isfinite(rel) or rel > 0.05: continue
        Km = VS["K"][r] * (L.W / 1920.0); Pm = backproject(D, Km, T).reshape(D.shape + (3,)); inbox = ((Pm >= lo - 0.02) & (Pm <= hi + 0.02)).all(-1) & (D > 0)
        if inbox.sum() < 50: continue
        Dm = np.where(inbox, D, 0).astype(np.float32); small = cv2.resize(rgb, (L.W, L.H), interpolation=cv2.INTER_AREA); fx, fy, cx, cy = Km
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(np.ascontiguousarray(small)), o3d.geometry.Image(Dm), depth_scale=1.0, depth_trunc=4.0, convert_rgb_to_intensity=False)
        vol.integrate(rgbd, o3d.camera.PinholeCameraIntrinsic(L.W, L.H, fx, fy, cx, cy), np.linalg.inv(T)); n += 1
    mesh = vol.extract_triangle_mesh()
    if len(mesh.triangles) == 0: print(f"  의자 #{ch['id']}: 메쉬 없음"); continue
    mesh = mesh.crop(o3d.geometry.AxisAlignedBoundingBox(lo, hi)); cl, cn, ca = mesh.cluster_connected_triangles(); cl, ca = np.asarray(cl), np.asarray(ca)
    mesh.remove_triangles_by_mask(ca[cl] < 0.002); mesh.remove_unreferenced_vertices()                    # 20 cm² 안 되는 부스러기는 뺌
    v, f, c = np.asarray(mesh.vertices), np.asarray(mesh.triangles), np.asarray(mesh.vertex_colors)
    if len(f): ev.append(v); ef.append(f + base); ec.append(c); base += len(v)
    made.append(dict(chair=ch["id"], center=np.round((lo + hi) / 2, 3).tolist(), normal=[1.0, 0.0, 0.0], frames=n, pass_frames=len(best), align_rel_median=round(float(np.nanmedian(rels)), 4) if rels else None, faces=int(len(f))))
    print(f"  의자 #{ch['id']}: 구간 {len(best)}장 중 {n}장 합침 · 맞춤 오차 가운데 {100 * np.nanmedian(rels):.1f}% · 면 {len(f)} ({time.time() - t0:.0f}초)", flush=True)
print(f"의자 {len(made)}개 · {time.time() - t0:.0f}초")
if "--dry" in sys.argv: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev: np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32))
res["ld_chairs"] = made; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
