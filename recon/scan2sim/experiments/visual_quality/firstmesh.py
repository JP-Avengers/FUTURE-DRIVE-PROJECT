"""시험: '찍힌 곳은 처음 것만, 안 찍힌 곳은 나중 것으로'.
시간 순서로 합치면서, 구간(기본 10초)이 끝날 때마다 지금까지의 메쉬를 꺼내 둔다. 다음 구간의 프레임은 그 메쉬를 자기 자리에서 그려 보고,
이미 면이 있는 화소(깊이가 tol 안에서 같음)는 빼고 아직 면이 없는 화소만 합친다.  python firstmesh.py <작업> <출력 폴더> [tol=0.25] [구간 s=10] [최대 깊이=4.0]"""
import sys, os, json, time, numpy as np, cv2, open3d as o3d
import vtc
from scan2sim import stray_mesh, stray_quality, stray_fix

def run(job, out, tol=0.25, seg_s=10.0, zmax=4.0, voxel=0.02, log=print):
    os.makedirs(os.path.join(out, "build"), exist_ok=True); mp, bd = os.path.join(job, "input_map"), os.path.join(job, "build")
    fr = stray_mesh.read_map(mp); info, _ = stray_quality._pose_fix(mp, bd)
    P = np.asarray(stray_fix.apply_fix(fr["times"], fr["poses"], info) if info else fr["poses"]); t = fr["times"]; N = len(t)
    w, h, fx, fy, cx, cy = fr["intrinsic"]; intr = o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)
    u, v = np.meshgrid(np.arange(w), np.arange(h)); dirs = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, float)], -1).astype(np.float32); nrm = np.linalg.norm(dirs, axis=-1)
    vol = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=voxel, sdf_trunc=4 * voxel, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
    scene = None; seg_end = t[0] + seg_s; t0 = time.time(); kept = total = 0; tx = 0.0; K5 = np.ones((5, 5), np.uint8)
    for k in np.argsort(t):
        if t[k] >= seg_end:                                     # 구간이 끝남 → 지금까지의 메쉬를 '이미 찍힌 곳'의 기준으로
            te = time.time(); m = vol.extract_triangle_mesh()
            if len(m.triangles):
                scene = o3d.t.geometry.RaycastingScene(); scene.add_triangles(o3d.core.Tensor(np.asarray(m.vertices, np.float32)), o3d.core.Tensor(np.asarray(m.triangles, np.uint32)))
            tx += time.time() - te
            while t[k] >= seg_end: seg_end += seg_s
        c = cv2.cvtColor(cv2.imread(fr["color"][k]), cv2.COLOR_BGR2RGB); d = cv2.imread(fr["depth"][k], cv2.IMREAD_UNCHANGED)
        D = d.astype(np.float32) / 1000; valid = (D > 0) & (D < zmax); d = np.where(valid, d, 0).astype(np.uint16)
        if scene is not None and valid.any():
            R, o = P[k][:3, :3].astype(np.float32), P[k][:3, 3].astype(np.float32)
            rays = np.concatenate([np.broadcast_to(o, dirs.shape), (dirs / nrm[..., None]) @ R.T], -1).astype(np.float32)
            zm = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy() / nrm          # 광선 길이 → 깊이
            have = np.isfinite(zm) & (np.abs(zm - D) < tol) & valid
            have = cv2.morphologyEx(have.astype(np.uint8), cv2.MORPH_CLOSE, K5) > 0     # 바늘구멍 메움 (점점이 합쳐지지 않게)
            new = valid & ~have
            new = cv2.morphologyEx(new.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0   # 낱알 화소는 버림
            d = np.where(new, d, 0).astype(np.uint16); kept += int(new.sum())
        else: kept += int(valid.sum())
        total += int(valid.sum())
        if d.any():
            rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(np.ascontiguousarray(c)), o3d.geometry.Image(np.ascontiguousarray(d)), depth_scale=1000.0, depth_trunc=zmax + 0.5, convert_rgb_to_intensity=False)
            vol.integrate(rgbd, intr, np.linalg.inv(P[k]))
    mesh = vol.extract_triangle_mesh(); o3d.io.write_triangle_mesh(os.path.join(out, "build", "mesh_raw.ply"), mesh)
    log(f"깊이 화소의 {100 * kept / max(total, 1):.0f}% 만 합침 (나머지는 이미 찍힌 곳) · 삼각형 {len(mesh.triangles):,} · 전체 {time.time() - t0:.0f}s (그중 중간 메쉬 꺼내기 {tx:.0f}s)")

if __name__ == "__main__":
    a = sys.argv; run(a[1], a[2], float(a[3]) if len(a) > 3 else 0.25, float(a[4]) if len(a) > 4 else 10.0, float(a[5]) if len(a) > 5 else 4.0)
