"""TSDF 합치기: 지금(legacy ScalableTSDFVolume, 한 스레드) 대 텐서(VoxelBlockGrid, CPU 멀티스레드) — 시간 · 삼각형 수 · 메쉬 거리 (README 6 장, 12/11 — 결과: 1.3 배뿐 · 중앙 0.9 cm 다름 · 복원 정확도 나빠져 뺌)
사용: RECON=<recon 폴더> python tsdf_tensor_bench.py <map_root> <build_dir(legacy mesh_raw.ply 있는 곳)> <out_dir>   (FRAMES=60 으로 앞 장만)"""
import json, os, sys, time, collections
os.environ.setdefault("S2S_FIX_PROCS", "0")   # 프로세스 풀(spawn)이 이 스크립트를 다시 실행하지 않게 — 스레드만
from concurrent.futures import ThreadPoolExecutor
import numpy as np, cv2
import open3d as o3d, open3d.core as o3c
sys.path.insert(0, os.environ["RECON"])
from scan2sim import stray_mesh, png_cache

map_root, build_dir, out_dir = sys.argv[1:4]
os.makedirs(out_dir, exist_ok=True)
fr = stray_mesh.read_map(map_root)
meta = json.load(open(os.path.join(build_dir, "tsdf_meta.json"), encoding="utf-8"))
pf = json.load(open(os.path.join(build_dir, "pose_fix.json"), encoding="utf-8"))
# 보정된 자세: build 의 pose_fix.json 은 info — 자세 자체는 맵 폴더의 자세에 보정이 적용된 것이 아니므로 stray_fix 로 다시 적용
from scan2sim import stray_fix
poses = fr["poses"]
fix_name = meta["pose_fix"]["name"]
print("pose_fix", fix_name, "frames", len(fr["ids"]), "legacy integrate_s", meta["timing"].get("integrate_s"), "extract_s", meta["timing"].get("extract_s"), "tri", meta["triangles"])
new, info, _nm = stray_mesh._fix_poses(fr, poses, fix_name, None, None, print)
poses = np.asarray(new, float)
w, h, fx, fy, cx, cy = fr["intrinsic"]
n = min(len(fr["ids"]), int(os.environ.get("FRAMES", 10**9)))
voxel, trunc_v, depth_trunc = meta["tsdf"]["voxel"], meta["tsdf"]["sdf_trunc_voxels"], meta["tsdf"]["depth_trunc"]

def load(k):
    c = cv2.imread(fr["color"][k], cv2.IMREAD_COLOR); d = png_cache.read(fr["depth"][k])
    return np.ascontiguousarray(cv2.cvtColor(c, cv2.COLOR_BGR2RGB)), np.ascontiguousarray(d.copy())

def frames():
    with ThreadPoolExecutor(2) as ex:
        q = collections.deque(ex.submit(load, k) for k in range(min(4, n)))
        for k in range(n):
            c, d = q.popleft().result()
            if k + 4 < n: q.append(ex.submit(load, k + 4))
            yield k, c, d

def run_tensor(block_res, wthr, tag):
    dev = o3c.Device("CPU:0")
    vbg = o3d.t.geometry.VoxelBlockGrid(attr_names=("tsdf", "weight", "color"), attr_dtypes=(o3c.float32, o3c.float32, o3c.float32),
                                        attr_channels=((1), (1), (3)), voxel_size=voxel, block_resolution=block_res, block_count=200000, device=dev)
    K = o3c.Tensor([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], o3c.float64)
    t = time.time()
    for k, c, d in frames():
        depth = o3d.t.geometry.Image(o3c.Tensor(d)); color = o3d.t.geometry.Image(o3c.Tensor(c))
        ext = o3c.Tensor(np.linalg.inv(poses[k]), o3c.float64)
        coords = vbg.compute_unique_block_coordinates(depth, K, ext, 1000.0, depth_trunc)
        vbg.integrate(coords, depth, color, K, K, ext, 1000.0, depth_trunc, float(trunc_v))
    ti = time.time() - t; t = time.time()
    m = vbg.extract_triangle_mesh(weight_threshold=float(wthr)).to_legacy()
    te = time.time() - t
    p = os.path.join(out_dir, f"tensor_{tag}.ply"); o3d.io.write_triangle_mesh(p, m)
    print(f"[tensor {tag}] block {block_res} wthr {wthr}: integrate {ti:.1f}s extract {te:.1f}s tri {len(m.triangles):,} blocks {vbg.hashmap().size()}", flush=True)
    return m

def run_legacy():
    vol = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=voxel, sdf_trunc=trunc_v * voxel, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
    intr = o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)
    t = time.time()
    for k, c, d in frames():
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(c), o3d.geometry.Image(d), depth_scale=1000.0, depth_trunc=depth_trunc, convert_rgb_to_intensity=False)
        vol.integrate(rgbd, intr, np.linalg.inv(poses[k]))
    ti = time.time() - t; t = time.time(); m = vol.extract_triangle_mesh(); te = time.time() - t
    print(f"[legacy] integrate {ti:.1f}s extract {te:.1f}s tri {len(m.triangles):,}", flush=True)
    return m

def dist(a, b, tag):
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(b))
    pts = np.asarray(a.sample_points_uniformly(200000).points, np.float32)
    d = sc.compute_distance(o3c.Tensor(pts)).numpy()
    print(f"[dist {tag}] median {np.median(d)*100:.3f} cm · 95% {np.percentile(d,95)*100:.3f} cm · >2cm {np.mean(d>0.02)*100:.2f}% · >5cm {np.mean(d>0.05)*100:.3f}%", flush=True)

leg = run_legacy()
ref = o3d.io.read_triangle_mesh(os.path.join(build_dir, "mesh_raw.ply"))
print("engine mesh_raw tri", len(ref.triangles), "rerun legacy tri", len(leg.triangles))
for br, wt in [(8, 0.0), (8, 1.0), (16, 1.0)]:
    m = run_tensor(br, wt, f"b{br}_w{int(wt)}")
    dist(m, leg, f"tensor b{br} w{int(wt)} → legacy"); dist(leg, m, f"legacy → tensor b{br} w{int(wt)}")
