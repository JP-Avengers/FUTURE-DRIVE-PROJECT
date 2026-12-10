"""Polycam 등 사진 텍스처 메쉬 (GLB · glTF) → Isaac Sim 용 USD. 키프레임 · 자세 없이 메쉬 하나만 받았을 때.

    python recon/pipeline/glb_to_usd.py --config recon/configs/<장소>.yaml [--out $OUT]
    python recon/pipeline/glb_to_usd.py --config <보정 설정> --patch-only   # 이미 만든 빌드에 바닥 구멍 판(FloorPatch)만 더함
    (run.py 가 input.format: glb 이면 build 단계에서 이걸 부름)

1) 불러오기: 노드 변환 적용, Y-up → Z-up (glTF 규약), 단위 m (input.scale 로 바꿀 수 있음)
2) 수평 · 바닥 높이: 위를 향한 면 중 가장 넓은 높이 = 바닥 → 그 면에 맞춰 기울기 보정, 바닥 = z 0
3) 보이는 부분: GLB 의 부분(primitive)마다 Visual<k> prim — UV · 사진 텍스처 그대로 (정점 색만 있으면 정점 색)
4) 충돌: 합친 메쉬를 정리 · 줄이고, 스캔 바닥 대신 평평한 바닥 한 장 + 경계벽 (겹친 바닥 = PhysX 멈춤)
5) 주행 경로가 없으므로 바닥 빈 곳의 뼈대(skeleton)를 따라 가상 경로 → drive_path.json (visibility · 미리보기용)
출력: <out>/usd/<name>_scene.usda · _mesh.usdc · textures/, visual.ply (점검용), transform.json, report.json, drive_path.json,
      floor_samples.npz (보이는 바닥 정점 xy · 색 — 받침 바닥 색과 --patch-only 의 판 색)
"""
import argparse
import json
import os
import time

import numpy as np
import open3d as o3d
import trimesh
from PIL import Image
from scipy import ndimage
from scipy.spatial import cKDTree

import config
from mesh_utils import Footprint, Ground, _interp_xy, tri_clusters
from usd_utils import verify_scene, write_scene

Y_UP_TO_Z_UP = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)   # (x, y, z) → (x, −z, y)


def load_parts(path, up="y", scale=1.0):
    """GLB → [(이름, o3d 메쉬 (정점 · 삼각형 · 정점 색), uv (N,2) 또는 None, PIL 텍스처 또는 None)] (Z-up, m)."""
    A = (Y_UP_TO_Z_UP if up == "y" else np.eye(4)) @ np.diag([scale, scale, scale, 1.0])
    parts = []
    if path.lower().endswith(".ply"):                            # 형상 메쉬(ply, 정점 색) — open3d 가 trimesh 보다 4~5 배 빨리 읽음 (복도 638만 삼각형: 7.6 → 1.5 s). 값은 같음 (float32 → float64 · 색 /255)
        m = o3d.io.read_triangle_mesh(path)
        if len(m.triangles) == 0:
            raise SystemExit(f"{path}: 삼각형 메쉬가 없음")
        v = np.asarray(m.vertices)
        if not np.allclose(A, np.eye(4)):
            m.vertices = o3d.utility.Vector3dVector(trimesh.transform_points(v, A))
        m.compute_vertex_normals()
        return [("mesh", m, None, None)]
    sc = trimesh.load(path, force="scene", process=False)
    for node in sc.graph.nodes_geometry:
        T, gname = sc.graph[node]
        g = sc.geometry[gname]
        if not isinstance(g, trimesh.Trimesh) or len(g.faces) == 0:
            continue
        v = trimesh.transform_points(np.asarray(g.vertices, float), A @ T)
        m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v), o3d.utility.Vector3iVector(np.asarray(g.faces)))
        uv, img = None, None
        vis = g.visual
        if isinstance(vis, trimesh.visual.TextureVisuals):
            mat = vis.material
            img = getattr(mat, "baseColorTexture", None) or getattr(mat, "image", None)
            if vis.uv is not None and img is not None:
                uv = np.asarray(vis.uv, float)                   # trimesh 가 이미 v 를 뒤집어 둠 (0 = 아래) → USD st 와 같음
            else:
                col = getattr(mat, "baseColorFactor", None) or getattr(mat, "main_color", None)
                if col is not None:
                    m.paint_uniform_color(np.asarray(col[:3], float) / (255.0 if np.max(col) > 1 else 1.0))
        elif vis is not None and vis.kind == "vertex":
            m.vertex_colors = o3d.utility.Vector3dVector(np.asarray(vis.vertex_colors)[:, :3] / 255.0)
        elif vis is not None and vis.kind == "face":
            fc = np.asarray(vis.face_colors)[:, :3] / 255.0       # 면 색 → 정점 색 (정점마다 붙은 면 평균)
            acc = np.zeros((len(v), 3)); cnt = np.zeros(len(v))
            for k in range(3):
                np.add.at(acc, g.faces[:, k], fc); np.add.at(cnt, g.faces[:, k], 1)
            m.vertex_colors = o3d.utility.Vector3dVector(acc / np.maximum(cnt, 1)[:, None])
        m.compute_vertex_normals()
        parts.append((str(node), m, uv, img))
    if not parts:
        raise SystemExit(f"{path}: 삼각형 메쉬가 없음")
    return parts


def merged(parts):
    out = o3d.geometry.TriangleMesh()
    for _, m, _, _ in parts:
        mm = o3d.geometry.TriangleMesh(m.vertices, m.triangles)
        out += mm
    out.compute_triangle_normals()
    return out


def find_floor(mesh, c):
    """위를 향한 면의 넓이로 높이 히스토그램 → 가장 넓은 낮은 층 = 바닥. 그 면들로 평면을 맞춰 기울기 보정 행렬.
    → (4x4 수평 · 바닥 z0 변환, 통계)"""
    v, t = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    tn = np.asarray(mesh.triangle_normals)
    cen = v[t].mean(1)
    area = 0.5 * np.linalg.norm(np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]), axis=1)
    up = tn[:, 2] > np.cos(np.radians(c.get("max_tilt_deg", 15)))
    if area[up].sum() < 0.5:
        raise SystemExit("바닥(위를 향한 넓은 면)을 못 찾음 — input.up 축 확인 (Polycam GLB 는 y)")
    z = cen[up, 2]
    bins = np.arange(z.min() - 0.05, z.max() + 0.05, 0.02)
    h, e = np.histogram(z, bins=bins, weights=area[up])
    big = h >= 0.3 * h.max()                                   # 넓은 층 중 가장 낮은 것 = 바닥 (탁자 위 · 계단 위가 더 넓어도)
    k = int(np.argmax(big))
    k = k + int(np.argmax(h[k:k + 5]))                          # 그 근처 봉우리
    z0 = 0.5 * (e[k] + e[k + 1])
    sel = up & (np.abs(cen[:, 2] - z0) < 0.05)
    # 바닥 평면: 넓이 가중 최소제곱을 되풀이 (2 cm 넘게 벗어난 면은 빼고 다시). 무작위 표본(RANSAC)을 쓰지 않음 —
    # 실행마다 평면이 1 cm 안팎 달라져 진단 수치 · 결함 수가 흔들렸고, Open3D 의 RANSAC 은 씨앗을 줘도 스레드 때문에 같지 않았음 (11.23)
    P, wgt = cen[sel], area[sel]
    c0 = np.average(P, axis=0, weights=wgt)
    Q = P - c0
    keep = np.ones(len(Q), bool)
    coef = np.zeros(3)
    for _ in range(8):
        A = np.c_[Q[keep, 0], Q[keep, 1], np.ones(int(keep.sum()))] * np.sqrt(wgt[keep])[:, None]
        coef = np.linalg.lstsq(A, Q[keep, 2] * np.sqrt(wgt[keep]), rcond=None)[0]
        res = np.abs(Q[:, 2] - (coef[0] * Q[:, 0] + coef[1] * Q[:, 1] + coef[2])) / np.sqrt(1 + coef[0] ** 2 + coef[1] ** 2)
        new = res < 0.02
        if new.sum() < 3 or np.array_equal(new, keep):
            break
        keep = new
    n = np.array([-coef[0], -coef[1], 1.0])
    n /= np.linalg.norm(n)
    d = -float(n @ (c0 + [0, 0, coef[2]]))                      # n·p + d = 0
    inl = np.nonzero(keep)[0]
    ax = np.cross(n, [0, 0, 1.0])
    s, co = np.linalg.norm(ax), n[2]
    R = np.eye(3)
    if s > 1e-9:                                                # n → +Z 회전 (로드리게스)
        k_ = ax / s
        K = np.array([[0, -k_[2], k_[1]], [k_[2], 0, -k_[0]], [-k_[1], k_[0], 0]])
        R = np.eye(3) + s * K + (1 - co) * K @ K
    M = np.eye(4)
    M[:3, :3] = R
    p0 = -d * n                                                 # 평면 위 점
    M[:3, 3] = -(R @ p0) * [0, 0, 1]                            # 바닥 = z 0 (수평 이동은 origin 에서)
    tilt = float(np.degrees(np.arccos(np.clip(co, -1, 1))))
    return M, dict(floor_tilt_deg=round(tilt, 2), floor_area_m2=round(float(area[sel].sum()), 1),
                   floor_plane_inlier_pct=round(100 * len(inl) / max(1, sel.sum()), 1))


def drop_floating(parts, ground, c):
    """땅에 닿지 않고 떠 있는 조각(이어진 덩어리의 가장 낮은 점이 바닥 위 float_h_m 보다 높음)을 부분마다 지움. → (새 parts, 지운 삼각형 수)"""
    allm = merged(parts)
    allm.remove_duplicated_vertices()                         # 부분(텍스처 장) 사이 이음매를 이어 붙임 — 삼각형 순서는 그대로
    v, t = np.asarray(allm.vertices), np.asarray(allm.triangles)
    lab, cnt, _ = allm.cluster_connected_triangles()
    lab, cnt = np.asarray(lab), np.asarray(cnt)
    rel = v[:, 2] - (ground.height(v[:, :2]) if ground is not None else 0.0)
    low = np.full(len(cnt), np.inf)
    np.minimum.at(low, lab, rel[t].min(1))
    drop = ((low > c.get("float_h_m", 0.3)) & (cnt < c.get("float_max_tris", 20000)))[lab]
    out, k = [], 0
    for name, m, uv, img in parts:
        n = len(m.triangles)
        keep = ~drop[k:k + n]
        k += n
        if keep.all():
            out.append((name, m, uv, img))
            continue
        tri = np.asarray(m.triangles)[keep]
        used, inv = np.unique(tri, return_inverse=True)
        mm = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.asarray(m.vertices)[used]), o3d.utility.Vector3iVector(inv.reshape(-1, 3)))
        if m.has_vertex_colors():
            mm.vertex_colors = o3d.utility.Vector3dVector(np.asarray(m.vertex_colors)[used])
        mm.compute_vertex_normals()
        if len(tri):
            out.append((name, mm, None if uv is None else uv[used], img))
    return out, int(drop.sum())


def redact(parts, path):
    """가릴 상자(씬 좌표) 안의 삼각형이 쓰는 텍스처 자리를 한 가지 색(그 자리 중앙값)으로 덮음 — 차 번호판 등. 형상은 그대로.
    파일: {"boxes": [{"center": [x,y,z], "right": [..], "fwd": [..], "half": [가로, 세로(z), 깊이]}]} → (새 parts, 덮은 화소 수)"""
    from PIL import ImageDraw
    boxes = json.load(open(path, encoding="utf-8"))["boxes"]
    out, npx = [], 0
    for name, m, uv, img in parts:
        if uv is None:
            out.append((name, m, uv, img))
            continue
        v, t = np.asarray(m.vertices), np.asarray(m.triangles)
        arr = None
        for b in boxes:
            d = v - np.array(b["center"])
            inside = (np.abs(d @ np.array(b["right"])) < b["half"][0]) & (np.abs(d[:, 2]) < b["half"][1]) & (np.abs(d @ np.array(b["fwd"])) < b["half"][2])
            tri = t[inside[t].any(1)]
            if len(tri) == 0:
                continue
            if arr is None:
                arr = np.asarray(img.convert("RGB")).copy()
            H, W = arr.shape[:2]
            mask = Image.new("L", (W, H), 0)
            dr = ImageDraw.Draw(mask)
            px = np.c_[uv[:, 0] % 1.0 * W, (1 - uv[:, 1] % 1.0) * H]
            for a in tri:
                dr.polygon([tuple(px[i]) for i in a], fill=255, outline=255)
            mk = ndimage.binary_dilation(np.asarray(mask) > 0, iterations=2)
            arr[mk] = np.median(arr[mk], axis=0)
            npx += int(mk.sum())
        out.append((name, m, uv, img if arr is None else Image.fromarray(arr)))
    return out, npx


def warp_parts(parts, path):
    """기준 맵에 맞게 휘는 변형(npz)을 정점에 적용 — 혼합 맵: 폴리캠 안의 틀어짐 · 축척 · 기울기를 기준 맵에 맞춤.
    dxy[ix, iy, 2] (lo · cell 격자, 놓은 좌표 → 수평 변위) 를 더한 뒤, dz[ix, iy] (zlo · zcell 격자, 휜 좌표 → 기준 바닥과의 높이 차) 를 뺌."""
    w = np.load(path)
    mx = 0.0
    for _, m, _, _ in parts:
        v = np.asarray(m.vertices).copy()
        f = (v[:, :2] - w["lo"]) / float(w["cell"])
        d = np.stack([ndimage.map_coordinates(w["dxy"][..., k], [f[:, 0], f[:, 1]], order=1, mode="nearest") for k in range(2)], 1)
        v[:, :2] += d
        fz = (v[:, :2] - w["zlo"]) / float(w["zcell"]) - 0.5
        v[:, 2] -= ndimage.map_coordinates(w["dz"], [fz[:, 0], fz[:, 1]], order=1, mode="nearest")
        m.vertices = o3d.utility.Vector3dVector(v)
        m.compute_vertex_normals()
        mx = max(mx, float(np.hypot(d[:, 0], d[:, 1]).max()))
    return mx


def base_points(usdc, prims):
    """기준 맵 USD 의 prim 정점 (범위 합치기용)."""
    from pxr import Usd, UsdGeom
    st = Usd.Stage.Open(usdc)
    root = st.GetDefaultPrim().GetPath()
    return np.vstack([np.array(UsdGeom.Mesh(st.GetPrimAtPath(root.AppendChild(p))).GetPointsAttr().Get()) for p in prims])


def add_base_prims(mesh_path, usdc, prims, drop):
    """기준 맵 USD 의 보이는 prim(바닥 등)과 그 재질 · 텍스처를 이 맵의 메쉬 파일로 옮기고 drop 만큼 내림 (위에 얹는 스캔 바닥과 겹쳐 깜빡이지 않게).
    스캔 바닥에 구멍이 있거나 범위가 모자란 곳에서 기준 맵 바닥이 보임."""
    import shutil
    from pxr import Sdf, Usd, UsdGeom, Vt
    src, dst = Sdf.Layer.FindOrOpen(usdc), Sdf.Layer.FindOrOpen(mesh_path)
    root = Sdf.Path("/" + src.defaultPrim)
    if src.defaultPrim != dst.defaultPrim:
        raise SystemExit(f"base_map: 루트 prim 이름이 다름 ({src.defaultPrim} / {dst.defaultPrim}) — name 을 같게")
    for p in prims:
        Sdf.CopySpec(src, root.AppendChild(p), dst, root.AppendChild(p))
    from pxr import UsdShade
    sst = Usd.Stage.Open(usdc)
    files = set()
    for p in prims:                                             # 옮긴 prim 에 묶인 재질과 그 재질이 쓰는 텍스처만
        mat = UsdShade.MaterialBindingAPI(sst.GetPrimAtPath(root.AppendChild(p))).GetDirectBinding().GetMaterial()
        if not mat:
            continue
        mp = mat.GetPath()
        if not dst.GetPrimAtPath(mp):
            if not dst.GetPrimAtPath(mp.GetParentPath()):
                Sdf.CreatePrimInLayer(dst, mp.GetParentPath())
            Sdf.CopySpec(src, mp, dst, mp)
        for sh in Usd.PrimRange(mat.GetPrim()):
            f = UsdShade.Shader(sh).GetInput("file") if sh.IsA(UsdShade.Shader) else None
            if f and f.Get() is not None:
                files.add(os.path.basename(f.Get().path))
    dst.Save()
    st = Usd.Stage.Open(mesh_path)
    for p in prims:
        g = UsdGeom.Mesh(st.GetPrimAtPath(root.AppendChild(p)))
        pts = np.array(g.GetPointsAttr().Get())
        pts[:, 2] -= drop
        g.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(pts.astype(np.float32)))
        g.GetExtentAttr().Set(Vt.Vec3fArray.FromNumpy(np.array([pts.min(0), pts.max(0)], np.float32)))
    st.GetRootLayer().Save()
    td = os.path.join(os.path.dirname(usdc), "textures")
    os.makedirs(os.path.join(os.path.dirname(mesh_path), "textures"), exist_ok=True)
    for f in files:
        if os.path.exists(os.path.join(td, f)):
            shutil.copy(os.path.join(td, f), os.path.join(os.path.dirname(mesh_path), "textures", f))


def match_base_color(mesh_path, prim, visuals, materials, ground, band, near_m=3.0, mode="holes"):
    """기준 맵에서 가져온 바닥의 텍스처 색을 얹은 스캔 바닥 색에 맞춤 — 스캔 바닥의 구멍으로 기준 맵 바닥이 보일 때 이음매가 덜 보이게.
    기준 바닥 중 스캔 바닥이 없는 자리(구멍)의 색 중앙값 → 그 둘레 near_m 안 스캔 바닥 색 중앙값이 되도록 채널마다 한 배율 (이 맵에 복사한 텍스처만 바꿈)."""
    from pxr import Usd, UsdGeom, UsdShade
    pts, cols = [], []
    for name, m in visuals.items():                             # 스캔 바닥 정점과 그 색
        if name not in materials or materials[name].get("uv") is None:
            continue
        v, n = np.asarray(m.vertices), np.asarray(m.vertex_normals)
        sel = (n[:, 2] > 0.9) & (np.abs(v[:, 2] - (ground.height(v[:, :2]) if ground else 0.0)) < band)
        if not sel.any():
            continue
        im = np.asarray(Image.open(materials[name]["color"]).convert("RGB")) / 255.0
        uv = np.asarray(materials[name]["uv"])[sel] % 1.0
        pts.append(v[sel, :2])
        cols.append(im[((1 - uv[:, 1]) * (im.shape[0] - 1)).astype(int), (uv[:, 0] * (im.shape[1] - 1)).astype(int)])
    pts, cols = np.vstack(pts), np.vstack(cols)
    st = Usd.Stage.Open(mesh_path)
    g = UsdGeom.Mesh(st.GetPrimAtPath(f"/{st.GetDefaultPrim().GetName()}/{prim}"))
    bp = np.array(g.GetPointsAttr().Get())[:, :2]
    buv = np.array(UsdGeom.PrimvarsAPI(g).GetPrimvar("st").Get())
    tex = None
    for sh in st.Traverse():
        if sh.GetName() == "ColorTex" and prim in str(sh.GetPath()):
            tex = UsdShade.Shader(sh).GetInput("file").Get().resolvedPath
    if tex is None:
        return None
    if mode == "overlap":                                       # 두 바닥이 겹치는 자리에서 같은 곳의 색끼리 견줌 (구멍이 작거나 구멍 자리의 기준 색이 어두울 때)
        d, j = cKDTree(pts).query(bp)
        ov = (d < 0.1) & (buv >= 0).all(1) & (buv <= 1).all(1)
        if ov.sum() < 100:
            return None
        im = np.asarray(Image.open(tex).convert("RGB")).astype(np.float32) / 255.0
        src = im[((1 - buv[ov, 1]) * (im.shape[0] - 1)).astype(int), (buv[ov, 0] * (im.shape[1] - 1)).astype(int)]
        gain = np.median(cols[j[ov]], axis=0) / np.maximum(np.median(src, axis=0), 1e-3)
        Image.fromarray((np.clip(im * gain, 0, 1) * 255).astype(np.uint8)).save(tex, quality=92)
        return np.round(gain, 3).tolist()
    hole = cKDTree(pts).query(bp)[0] > 0.3                      # 기준 바닥 정점 중 스캔 바닥이 없는 자리
    if hole.sum() < 100:
        return None
    step = max(1, int(hole.sum() // 20000))
    hp = bp[hole][::step]
    near = np.unique(np.concatenate(cKDTree(pts).query_ball_point(hp[::10], near_m)).astype(int))
    im = np.asarray(Image.open(tex).convert("RGB")).astype(np.float32) / 255.0
    huv = buv[hole][::step]
    ok = (huv >= 0).all(1) & (huv <= 1).all(1)
    src = im[((1 - huv[ok, 1]) * (im.shape[0] - 1)).astype(int), (huv[ok, 0] * (im.shape[1] - 1)).astype(int)]
    gain = np.median(cols[near], axis=0) / np.maximum(np.median(src, axis=0), 1e-3)
    Image.fromarray((np.clip(im * gain, 0, 1) * 255).astype(np.uint8)).save(tex, quality=92)
    return np.round(gain, 3).tolist()


def align_matrix(path):
    """맞춤 파일(json) → 4x4. 다른 맵(기준 좌표)에 맞춰 둔 변환을 그대로 씀 — 바닥 찾기 · 원점 옮기기를 건너뜀.
    xy = scale * R @ xy + t (수평 닮음 변환), z = scale * z − (a x' + b y' + c) (기준 바닥과의 높이 · 기울기 차, 없으면 0)."""
    T = json.load(open(path, encoding="utf-8"))
    if "matrix" in T:                                           # 4x4 를 통째로 (실내: 스캔 자체 바닥으로 수평 · z 0 을 잡은 것 + 수평 회전 · 이동)
        M = np.array(T["matrix"], float)
        return M, dict(align_file=os.path.basename(path), scale=round(float(np.cbrt(abs(np.linalg.det(M[:3, :3])))), 5),
                       yaw_deg=round(float(np.degrees(np.arctan2(M[1, 0], M[0, 0]))), 3), t_xy=np.round(M[:2, 3], 3).tolist(), floor_tilt_deg=T.get("own_floor_tilt_deg", 0.0))
    s, R, t = float(T["scale"]), np.array(T["R"], float), np.array(T["t"], float)
    a, b, c = T.get("z_plane", [0.0, 0.0, 0.0])
    M = np.eye(4)
    M[:2, :2] = s * R
    M[:2, 3] = t
    M[2, :2] = -(np.array([a, b]) @ (s * R))
    M[2, 2] = s
    M[2, 3] = -(a * t[0] + b * t[1] + c)
    tilt = float(np.degrees(np.arctan(np.hypot(a, b))))
    return M, dict(align_file=os.path.basename(path), scale=round(s, 5), yaw_deg=round(float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))), 3),
                   t_xy=np.round(t, 3).tolist(), floor_tilt_deg=round(tilt, 2))


def scan_ground(mesh, c):
    """평평하지 않은 바닥(실외): 스캔의 위를 향한 면으로 바닥 높이 격자를 만듦 (mesh_utils.Ground).
    1) 거친 칸(rough_cell_m)마다 위 향한 정점 높이의 낮은 쪽(15%) = 대략의 바닥 (차 지붕 · 보닛은 빠짐)
    2) 그 ± ground_band_m 안의 정점만으로 잔 칸(ground_cell_m) 중앙값 → 빈 칸(구멍 · 차 밑)은 둘레에서 보간 → 다듬기"""
    v, n = np.asarray(mesh.vertices), np.asarray(mesh.vertex_normals)
    up = n[:, 2] > 0.9
    p = v[up]
    margin = 2.0
    lo = v[:, :2].min(0) - margin

    def cells(cell, pts, stat):
        shape = np.ceil((v[:, :2].max(0) + margin - lo) / cell).astype(int) + 1
        ij = np.floor((pts[:, :2] - lo) / cell).astype(int)
        key = ij[:, 0] * shape[1] + ij[:, 1]
        order = np.lexsort((pts[:, 2], key))
        keys, start, count = np.unique(key[order], return_index=True, return_counts=True)
        grid = np.full(shape, np.nan)
        ok = count >= 3
        grid.flat[keys[ok]] = pts[:, 2][order][start[ok] + (count[ok] * stat).astype(int)]
        have = ~np.isnan(grid)
        grid[~have] = _interp_xy(np.argwhere(have).astype(float), grid[have])(np.argwhere(~have).astype(float))
        return grid, have

    rc = c.get("rough_cell_m", 3.0)
    rough, _ = cells(rc, p, 0.15)
    rough = Ground(ndimage.median_filter(rough, size=3), lo, rc)
    near = np.abs(p[:, 2] - rough.height(p[:, :2])) < c.get("ground_band_m", 0.2)
    gc = c.get("ground_cell_m", 0.5)
    grid, have = cells(gc, p[near], 0.5)
    grid = ndimage.gaussian_filter(ndimage.median_filter(grid, size=3), c.get("ground_sigma_cells", 1.0))
    g = Ground(grid, lo, gc)
    g.stats = dict(cell_m=gc, floor_vertices=int(near.sum()), measured_cells=int(have.sum()),
                   z_range_m=[round(float(grid[have].min()), 2), round(float(grid[have].max()), 2)])
    return g


def floor_samples(visuals, materials, band, ground=None):
    """보이는 바닥 정점의 xy 와 색: 부분마다 위를 향한 바닥 높이 정점의 정점 색, 텍스처 부분은 그 정점 UV 자리의 텍스처 색. → (N,2), (N,3)"""
    pts, cols = [], []
    for name, m in visuals.items():
        v, n = np.asarray(m.vertices), np.asarray(m.vertex_normals)
        sel = (n[:, 2] > 0.9) & (np.abs(v[:, 2] - (ground.height(v[:, :2]) if ground else 0.0)) < band)
        if sel.sum() == 0:
            continue
        if name in materials:
            im = np.asarray(Image.open(materials[name]["color"]).convert("RGB")) / 255.0
            uv = np.asarray(materials[name]["uv"])[sel] % 1.0
            cols.append(im[((1 - uv[:, 1]) * (im.shape[0] - 1)).astype(int), (uv[:, 0] * (im.shape[1] - 1)).astype(int)])
        elif m.has_vertex_colors():
            cols.append(np.asarray(m.vertex_colors)[sel])
        else:
            continue
        pts.append(v[sel, :2])
    return (np.vstack(pts), np.vstack(cols)) if cols else (np.zeros((0, 2)), np.zeros((0, 3)))


def floor_color(visuals, materials, band, ground=None):
    """보이는 바닥 색 (중앙값)."""
    cols = floor_samples(visuals, materials, band, ground)[1]
    return np.median(cols, axis=0) if len(cols) else np.array([0.5, 0.5, 0.5])


def floor_patch_from_mask(path, ground, depth, pts, cols, k=64, wide=1024, blend_m=0.15):
    """보정 단계(scan2sim correct)가 고른 '보이는 바닥 구멍' 칸을 덮는 바닥 판 (FloorPatch prim, 통합 기록 R9). 충돌에는 안 넣음.
    path = npz (mask[H, W] = Nav2 지도 칸, 행 0 이 위쪽 · origin · cell). 높이 = 바닥 − depth (테두리에서 스캔 바닥과 겹친 곳은 스캔 바닥이 보이게).
    색 = 스캔 바닥에서 blend_m 안은 가까운 정점 k 개 색의 중앙값(이음매가 안 보이게), 더 안쪽은 wide 개 중앙값(둘레 평균 색)으로 넘어감 —
    가까운 색만 끌어오면 무늬 있는 바닥(타일)에서 옆 칸 색이 구멍 안으로 번짐. → (메쉬, 칸 수)"""
    z = np.load(path)
    mask, (ox, oy), c = z["mask"], z["origin"], float(z["cell"])
    iy, ix = np.nonzero(mask)
    if len(ix) == 0 or len(pts) == 0:
        return o3d.geometry.TriangleMesh(), 0
    i, j = ix, mask.shape[0] - 1 - iy                          # 열 → x, 아래에서 센 행 → y
    corners = np.stack([np.c_[i, j], np.c_[i + 1, j], np.c_[i + 1, j + 1], np.c_[i, j + 1]], axis=1)
    keys, inv = np.unique(corners.reshape(-1, 2), axis=0, return_inverse=True)
    q = inv.reshape(-1, 4)
    xy = np.c_[ox + keys[:, 0] * c, oy + keys[:, 1] * c]
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.c_[xy, (ground or Ground()).height(xy) - depth]),
                                  o3d.utility.Vector3iVector(np.vstack([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])))   # 위에서 봐서 반시계 → 법선 +Z
    tree = cKDTree(pts)
    d, nn = tree.query(xy, k=min(k, len(pts)))
    nw = tree.query(xy, k=min(wide, len(pts)))[1]
    w = np.clip(1 - d.reshape(len(xy), -1)[:, 0] / blend_m, 0, 1)[:, None]
    m.vertex_colors = o3d.utility.Vector3dVector(w * np.median(cols[nn.reshape(len(xy), -1)], axis=1) + (1 - w) * np.median(cols[nw.reshape(len(xy), -1)], axis=1))
    m.compute_vertex_normals()
    return m, len(ix)


def save_floor_samples(path, pts, cols):
    """보이는 바닥 정점 xy · 색을 저장 (float32). 전체 빌드와 --patch-only 가 같은 값으로 판 색을 정하도록 둘 다 이 값을 씀. → (pts, cols)"""
    pts, cols = np.asarray(pts, np.float32), np.asarray(cols, np.float32)
    np.savez(path, pts=pts, cols=cols)
    return pts.astype(np.float64), cols.astype(np.float64)


def patch_only(cfg, here, out):
    """이미 만든 빌드에 보이는 바닥 구멍 판(FloorPatch)만 더함 (scan2sim 보정 단계, 통합 기록 R16).
    판은 보이는 부분이고 충돌 · 바닥 높이 · 경로는 그대로라, 전체를 다시 만든 결과와 판 prim 의 순서만 다름 (복도 왕복 촬영본: 전체 다시 190초).
    쓰는 것: report.json · floor_samples.npz · ground.npz(있으면) · 메쉬 .usdc. 없으면 SystemExit(2) — 부른 쪽이 전체 빌드로 감."""
    from pxr import Usd
    from usd_utils import add_mesh
    t0 = time.time()
    rp, sp, fpc = os.path.join(out, "report.json"), os.path.join(out, "floor_samples.npz"), cfg.get("floor_patch") or {}
    if not (os.path.exists(rp) and os.path.exists(sp) and fpc.get("mask_file")):
        print("      판만 더할 수 없음 (report.json · floor_samples.npz · floor_patch.mask_file 중 없는 것이 있음) — 전체를 다시 만들 것")
        raise SystemExit(2)
    report = json.load(open(rp, encoding="utf-8"))
    mesh_path, scene_path = report["usd"]["mesh"], report["usd"]["scene"]
    gp = os.path.join(out, "ground.npz")
    ground = Ground.load(gp) if os.path.exists(gp) else None
    z = np.load(sp)
    pts, cols = z["pts"].astype(np.float64), z["cols"].astype(np.float64)
    patch, n = floor_patch_from_mask(os.path.join(here, fpc["mask_file"]), ground, fpc.get("depth_m", 0.005), pts, cols)
    pp = os.path.join(out, "floor_patch.ply")
    if os.path.exists(pp):
        os.remove(pp)
    st = Usd.Stage.Open(mesh_path)
    path = st.GetDefaultPrim().GetPath().AppendChild("FloorPatch")
    if st.GetPrimAtPath(path):
        st.RemovePrim(path)
    if n:
        add_mesh(st, path, patch, double_sided=True)            # 전체 빌드에서도 보이는 부분은 모두 양면
        o3d.io.write_triangle_mesh(pp, patch)
    st.GetRootLayer().Save()
    report["floor_patch"] = dict(cells=n, color_samples=len(pts), depth_m=fpc.get("depth_m", 0.005), patch_only=True)
    problems, counts = verify_scene(scene_path, mesh_path)
    report["usd"].update(mesh_mb=round(os.path.getsize(mesh_path) / 1e6, 2), problems=problems, prims=counts)
    report["patch_seconds"] = round(time.time() - t0, 1)
    json.dump(report, open(rp, "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    print(f"      보이는 바닥 구멍 판만 더함: 칸 {n:,} · {report['patch_seconds']}s | {'검증 통과' if not problems else '문제: ' + '; '.join(problems)}")
    if problems:
        raise SystemExit(1)


def decimate(mesh, target, how="fast"):
    """충돌 메쉬를 target 삼각형으로 줄임. how="fast"(기본): pyfqmr (Fast-Quadric-Mesh-Simplification, MIT) — open3d 와 같은 사분 오차 방식의 다른 구현.
    복도 594만 삼각형(3 cm 로 모은 뒤 257만 → 15만): open3d 81 s → 5 s. 원본 표면과의 거리 평균 0.30 → 0.35 cm · 95 % 0.97 → 1.21 cm · **최대 38 → 23 cm**
    (experiments/engine_speed 4-1, E 12/10 — 사용자: 최대가 좋아지니 쓰자). 목표에 못 미치면(비다양체가 많은 메쉬) 남은 만큼 open3d 로 마저 줄임.
    how="open3d": 예전 그대로 simplify_quadric_decimation (collision.decimate: open3d). pyfqmr 이 없으면 open3d 로"""
    if how == "fast":
        try:
            import pyfqmr
        except ImportError:
            print("      ⚠ pyfqmr 이 없어 open3d 로 줄임 (pip install pyfqmr)")
        else:
            s = pyfqmr.Simplify()
            s.setMesh(np.asarray(mesh.vertices), np.asarray(mesh.triangles))
            s.simplify_mesh(target_count=int(target), aggressiveness=7, preserve_border=True, max_iterations=200, verbose=False)
            v, f, _ = s.getMesh()
            out = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.asarray(v, float)), o3d.utility.Vector3iVector(np.asarray(f, np.int32)))
            out.remove_degenerate_triangles()
            out.remove_unreferenced_vertices()
            if len(out.triangles) > 1.1 * target:                  # 목표에 못 미침 → 남은 만큼 예전 방법으로 (여기서는 작아서 빠름)
                out.remove_non_manifold_edges()
                out = out.simplify_quadric_decimation(target_number_of_triangles=int(target))
            return out
    return mesh.simplify_quadric_decimation(target_number_of_triangles=int(target))

def collision_reduce(v, t, cc):
    """평평하게 편 메쉬(정점 v · 삼각형 t) → 충돌 물체 메쉬 (스캔 바닥 · 낮은 조각 뺌 · 줄임). → (정점, 삼각형, 뺀 바닥 삼각형 수, 바닥 아래로 뺀 수).
    glb_to_usd 의 [4/5] 가운데 가장 오래 걸리는 부분 (복도 638만: 정점 모으기 9 s · 줄이기 8 s · 덩이 나누기 5 s …) — _collision_child 가 따로 띄운 프로세스에서 돌림"""
    col = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v), o3d.utility.Vector3iVector(t))
    col.remove_duplicated_vertices()
    col.remove_degenerate_triangles()
    tri_c, n_c = tri_clusters(col.triangles)                    # = cluster_connected_triangles (같은 덩이, scipy 로 10 배 빠름)
    col.remove_triangles_by_mask(n_c[tri_c] < cc.get("min_cluster_tris", 200))
    col.compute_triangle_normals()
    vv, tt = np.asarray(col.vertices), np.asarray(col.triangles)
    cen = vv[tt].mean(1)
    scan_floor = (np.asarray(col.triangle_normals)[:, 2] > 0.9) & (np.abs(cen[:, 2]) < cc.get("floor_band_m", 0.03))
    if cc.get("low_h_m"):                                       # 바닥에 붙은 낮은 것(울퉁불퉁한 스캔 바닥 · 턱)도 뺌 — 바닥 한 장과 겹치면 로봇이 걸림
        scan_floor |= cen[:, 2] < cc["low_h_m"]
    below = np.zeros(len(cen), bool)
    if cc.get("below_floor_m") is not None:                     # 평평한 충돌 바닥보다 이만큼 넘게 아래로 꺼진 조각도 뺌 — 바닥 아래라 로봇에 닿지 않는데,
        # Nav2 지도(sim/nav2/make_map.py)는 0.5 m 칸마다 위를 보는 면의 가장 낮은 높이를 바닥으로 잡아, 그 칸에서 z=0 충돌 바닥이 "12 cm 넘는 장애물"이 됨
        # (통합 기록 R24, B 12/1: IT2호관 3층 · 복지관 3층 보정 전 지도의 약 2% = 5 m² 가 이런 가짜 장애물). low_h_m 을 쓰는 설정은 이미 다 지움
        below = (cen[:, 2] < -cc["below_floor_m"]) & ~scan_floor
        scan_floor |= below
    if cc.get("flat_floor", True):                              # 스캔 바닥은 빼고 평평한 한 장
        col.remove_triangles_by_mask(scan_floor)
    col.remove_unreferenced_vertices()
    if cc.get("min_cluster_tris_after"):                        # 바닥을 뺀 뒤 남은 부스러기
        tri_c, n_c = tri_clusters(col.triangles)
        col.remove_triangles_by_mask(n_c[tri_c] < cc["min_cluster_tris_after"])
        col.remove_unreferenced_vertices()
    if cc.get("tris") and len(col.triangles) > cc["tris"]:
        # 목표의 5배를 넘는 큰 메쉬(폰 LiDAR 로 방 하나 = 140만)는 먼저 3 cm 칸으로 정점을 모아 줄인 뒤 마무리 — 방 촬영본에서 이 단계가 41초였음.
        # 5배 안쪽(지금까지 확인한 GLB 들)은 전과 같은 결과
        pre = cc.get("pre_cluster_m", 0.03)
        if pre and len(col.triangles) > 5 * cc["tris"]:
            col = col.simplify_vertex_clustering(pre, contraction=o3d.geometry.SimplificationContraction.Average)
            col.remove_degenerate_triangles()
            col.remove_duplicated_triangles()
            # 정점을 모으면 한 변에 세 면 넘게 붙는 자리(비다양체 변)가 생기고, quadric 은 그 둘레를 못 접어 목표 전에 멈춤:
            # 복도 왕복 촬영본은 모은 뒤 257만 · 비다양체 변 72,847개 → 목표 10만 · 15만 모두 192,336 에서 멈췄음 (B 11.26). 그 변의 면을 먼저 지움
            if cc.get("decimate", "fast") == "open3d":          # fast(pyfqmr) 는 비다양체 변이 있어도 목표까지 접음 → 이 단계(복도 594만: 15 s)를 건너뜀
                col.remove_non_manifold_edges()
            col.remove_unreferenced_vertices()
        if len(col.triangles) > cc["tris"]:
            col = decimate(col, cc["tris"], cc.get("decimate", "fast"))
    return np.asarray(col.vertices).copy(), np.asarray(col.triangles).copy(), int(scan_floor.sum()), int(below.sum())


def _collision_child(conn):
    """충돌 프로세스 (collision_start 가 spawn): 미리 떠서 import 를 끝내 두고, (v, t, cc) 를 받으면 collision_reduce 결과를 돌려줌"""
    try:
        v, t, cc = conn.recv()
        conn.send(("ok", collision_reduce(v, t, cc)))
    except BaseException as e:
        conn.send(("err", f"{type(e).__name__}: {e}"))
    finally:
        conn.close()


def collision_start():
    """충돌 프로세스를 미리 띄움 (불러오기 · 수평 맞추기 동안 import 가 끝나게) → (process, conn). S2S_COLLISION_PROC=0 이면 None (이 프로세스에서 차례로)"""
    if os.environ.get("S2S_COLLISION_PROC", "1") == "0":
        return None
    import multiprocessing
    mp = multiprocessing.get_context("spawn")
    a, b = mp.Pipe()
    p = mp.Process(target=_collision_child, args=(b,), name="glb-collision", daemon=True)
    p.start()
    return p, a


def collision_result(worker, v, t, cc):
    """worker 에 일을 보내고 → 받는 함수 (나중에 부르면 그때까지 기다림). worker 가 None 이면 바로 계산해서 돌려주는 함수"""
    if worker is None:
        res = collision_reduce(v, t, cc)
        return lambda: res
    p, conn = worker
    conn.send((v, t, cc))

    def get():
        st, res = conn.recv()
        p.join()
        if st != "ok":
            raise SystemExit(f"충돌 메쉬 줄이기 실패: {res}")
        return res
    return get


def free_space(mesh, c):
    """바닥 빈 곳 격자: 바닥 범위 안에서, 로봇 높이(0.05 ~ robot_h_m) 물체로부터 clearance_m 떨어진 칸. → (Footprint, free bool)"""
    v = np.asarray(mesh.vertices)
    t = np.asarray(mesh.triangles)
    tn = np.asarray(mesh.triangle_normals)
    cen = v[t].mean(1)
    cell = c.get("cell_m", 0.05)
    floor = (tn[:, 2] > 0.9) & (np.abs(cen[:, 2]) < c.get("floor_band_m", 0.03))
    fp = Footprint(cen[floor, :2], cell)
    obst = ~floor & (cen[:, 2] > 0.05) & (cen[:, 2] < c.get("robot_h_m", 1.0))
    occ = np.zeros(fp.grid.shape, bool)
    ij = fp.index(cen[obst, :2])
    ok = (ij >= 0).all(1) & (ij < fp.grid.shape).all(1)
    occ[ij[ok, 0], ij[ok, 1]] = True
    dist = ndimage.distance_transform_edt(~occ & fp.grid) * cell   # 물체 · 바닥 밖까지 거리
    return fp, dist >= c.get("clearance_m", 0.3)


def skeleton_path(fp, free, c):
    """빈 곳의 뼈대를 따라 이어진 경로 (xy, 순서대로). 가장 큰 덩어리만, 가까운 점부터 이어 감."""
    from skimage.morphology import skeletonize
    lab, n = ndimage.label(free)
    if n == 0:
        return np.zeros((0, 2))
    big = lab == (np.argmax(np.bincount(lab.ravel())[1:]) + 1)
    sk = np.argwhere(skeletonize(big))
    if len(sk) < 2:
        sk = np.argwhere(big)[:2]
    xy = fp.lo + (sk + 0.5) * fp.cell
    step = c.get("path_step_m", 0.1)
    keep = [0]                                                  # 촘촘한 뼈대 점 → step 간격으로 솎기
    tree = cKDTree(xy)
    taken = np.zeros(len(xy), bool)
    for i in range(len(xy)):
        if not taken[i]:
            taken[tree.query_ball_point(xy[i], step * 0.9)] = True
            keep.append(i)
    pts = xy[sorted(set(keep))]
    order, left = [0], set(range(1, len(pts)))                  # 가까운 점부터 (멀리 뛰면 그 사이는 경로가 아님 — visibility 는 방향만 씀)
    while left:
        last = pts[order[-1]]
        j = min(left, key=lambda q: np.sum((pts[q] - last) ** 2))
        order.append(j)
        left.remove(j)
    return pts[order]


def path_poses(xy, h):
    """경로 xy → 카메라 자세 (광학 좌표계: x 오른쪽, y 아래, z 앞) — 진행 방향을 봄, 높이 h."""
    poses = []
    for i in range(len(xy)):
        a, b = xy[max(i - 1, 0)], xy[min(i + 1, len(xy) - 1)]
        f = np.r_[b - a, 0.0]
        f = f / np.linalg.norm(f) if np.linalg.norm(f) > 1e-6 else np.array([1.0, 0, 0])
        x = np.cross(f, [0, 0, 1.0])
        P = np.eye(4)
        P[:3, :3] = np.stack([x, np.cross(f, x), f], 1)
        P[:3, 3] = [xy[i, 0], xy[i, 1], h]
        poses.append(P)
    return poses


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    ap.add_argument("--out")
    ap.add_argument("--patch-only", action="store_true", help="이미 만든 빌드에 floor_patch 판만 더함 (충돌 · 지도는 그대로)")
    args = ap.parse_args()
    cfg = config.load(args.config)
    out = os.path.expanduser(args.out or cfg["out"])
    if args.patch_only:
        return patch_only(cfg, os.path.dirname(os.path.abspath(args.config)), out)
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    col_worker = collision_start()                              # 충돌 프로세스를 먼저 띄워 import(open3d 2~3 s)를 불러오기와 겹침
    inp = cfg["input"]
    path = os.path.join(os.path.expanduser(inp.get("root", ".")), inp["mesh"])
    report = dict(name=cfg["name"], input=dict(format="glb", mesh=inp["mesh"]))

    parts = load_parts(path, inp.get("up", "y"), float(inp.get("scale", 1.0)))
    whole = merged(parts)
    ext = np.ptp(np.asarray(whole.vertices), axis=0)
    n_tex = sum(p[2] is not None for p in parts)
    print(f"[1/5] 불러오기: 부분 {len(parts)}개 (사진 텍스처 {n_tex}) · 삼각형 {len(whole.triangles):,} · 범위 {np.round(ext, 2).tolist()} m")
    report["load"] = dict(parts=len(parts), textured=n_tex, triangles=len(whole.triangles), extent_m=np.round(ext, 3).tolist())
    if ext.max() > 500 or ext.max() < 0.5:
        print(f"      ⚠ 범위가 이상함 ({ext.max():.2f} m) — 단위 확인 (input.scale: cm 이면 0.01)")

    o = cfg.get("orient", {})
    if o.get("align_file"):                                     # 기준 맵에 맞춰 둔 변환 (설정 파일 옆)
        M, st = align_matrix(os.path.join(os.path.dirname(os.path.abspath(args.config)), o["align_file"]))
        st["floor_area_m2"] = "-"
    else:
        M, st = find_floor(whole, o)
    whole.transform(M)
    v = np.asarray(whole.vertices)
    if o.get("align_file"):
        pass
    elif o.get("origin", "min_corner") == "min_corner":
        M2 = np.eye(4)
        M2[:2, 3] = -v[:, :2].min(0)
        M = M2 @ M
        whole.transform(M2)
    elif o.get("origin") == "center":
        M2 = np.eye(4)
        M2[:2, 3] = -0.5 * (v[:, :2].min(0) + v[:, :2].max(0))
        M = M2 @ M
        whole.transform(M2)
    whole.compute_triangle_normals()
    whole.compute_vertex_normals()
    report["orient"] = st
    print(f"[2/5] 수평: 바닥 기울기 {st['floor_tilt_deg']}° 보정 · 바닥 면 {st['floor_area_m2']} m² → z 0")

    usd_dir = os.path.join(out, "usd")
    tex_dir = os.path.join(out, "glb_tex")
    os.makedirs(tex_dir, exist_ok=True)
    for _, m, _, _ in parts:
        m.transform(M)
        m.compute_vertex_normals()
    cl = cfg.get("clean", {})
    here = os.path.dirname(os.path.abspath(args.config))
    if cl.get("float_h_m"):                                     # 떠 있는 조각 지움 (보이는 층 · 충돌 둘 다)
        c0 = cfg.get("collision", {})                         # 휘기 전 좌표이므로 스캔 자체의 바닥 높이로 판단
        g0 = scan_ground(whole, c0) if (c0.get("ground") == "scan" or c0.get("ground_file")) else None
        parts, nd = drop_floating(parts, g0, cl)
        whole = merged(parts)
        whole.compute_vertex_normals()
        report["clean"] = dict(floating_tris_removed=nd)
        print(f"      떠 있는 조각: 삼각형 {nd:,} 지움")
    if cl.get("redact_file"):                                   # 번호판 등: 텍스처에서 가림
        parts, npx = redact(parts, os.path.join(here, cl["redact_file"]))
        report.setdefault("clean", {})["redacted_texels"] = npx
        print(f"      가림: 텍스처 화소 {npx:,} 덮음 ({cl['redact_file']})")
    if o.get("warp_file"):                                      # 혼합 맵: 기준 맵에 맞게 휨 (가릴 상자 · 떠 있는 조각은 휘기 전 좌표에서 처리)
        mx = warp_parts(parts, os.path.join(here, o["warp_file"]))
        whole = merged(parts)
        whole.compute_triangle_normals()
        whole.compute_vertex_normals()
        report["orient"]["warp"] = dict(file=o["warp_file"], max_shift_m=round(mx, 2))
        print(f"      휘기: 기준 맵에 맞춤 — 수평 변위 최대 {mx:.2f} m ({o['warp_file']})")
    bm = cfg.get("base_map")
    base_xy = base_points(os.path.expanduser(bm["usd"]), bm["prims"])[:, :2] if bm else np.zeros((0, 2))
    visuals, materials = {}, {}
    for k, (name, m, uv, img) in enumerate(parts):
        pname = "Visual" if len(parts) == 1 else f"Visual{k}"
        visuals[pname] = m
        if uv is not None:
            ext_ = "png" if img.mode in ("RGBA", "LA", "P") else "jpg"
            tp = os.path.join(tex_dir, f"{pname.lower()}_color.{ext_}")
            (img.convert("RGBA") if ext_ == "png" else img.convert("RGB")).save(tp, **({} if ext_ == "png" else dict(quality=95)))
            materials[pname] = dict(color=tp, uv=uv, tile_m=1.0)
    print(f"[3/5] 보이는 부분: prim {len(visuals)}개 · 사진 텍스처 {len(materials)}")

    cc = cfg.get("collision", {})
    ground = None
    flat = whole                                                # 바닥을 0 으로 편 사본 (바닥 · 물체 가르기 · 빈 곳 찾기는 여기서)
    if cc.get("ground") == "scan" or cc.get("ground_file"):
        if cc.get("ground_file"):                               # 기준 맵의 바닥 높이 지도 (혼합 맵: 충돌 바닥 = 기준 맵 바닥)
            ground = Ground.load(os.path.expanduser(cc["ground_file"]))
            ground.stats = dict(source=os.path.basename(cc["ground_file"]), cell_m=ground.cell, z_range_m="-")
            if cc.get("ground_outside") == "scan" and len(base_xy):   # 기준 맵 바닥이 측정된 범위 밖은 스캔(휜 뒤) 바닥 높이 — 거기는 기준 맵 높이가 보간값이라 못 믿음
                gs = scan_ground(whole, cc)
                ij = np.argwhere(np.ones(ground.grid.shape, bool))
                cxy = ground.lo + (ij + 0.5) * ground.cell
                ins = Footprint(base_xy, 0.1).shrunk(cc.get("ground_inside_margin_m", 0.5)).inside(cxy).reshape(ground.grid.shape)
                ground.grid = np.where(ins, ground.grid, gs.height(cxy).reshape(ground.grid.shape))
                ground.stats["outside"] = "scan"
                ground.stats["inside_cells"] = int(ins.sum())
        else:
            ground = scan_ground(whole, cc)
        ground.save(os.path.join(out, "ground.npz"))
        fv = np.asarray(whole.vertices).copy()
        fv[:, 2] -= ground.height(fv[:, :2])
        flat = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(fv), whole.triangles)
        flat.compute_triangle_normals()
        flat.compute_vertex_normals()
        report["ground"] = ground.stats
        print(f"      바닥 높이 지도 ({'기준 맵' if cc.get('ground_file') else '스캔'}): 칸 {ground.stats['cell_m']} m · 높이 {ground.stats['z_range_m']} m")
    # 충돌 물체 메쉬 (가장 오래 걸림) 는 미리 띄운 프로세스가 줄이는 동안 — 이 프로세스는 바닥 · 경로 · 보이는 부분(visual.ply)을 씀 (experiments/engine_speed 5 장)
    get_col = collision_result(col_worker, np.asarray(flat.vertices), np.asarray(flat.triangles), dict(cc))
    colliders = {}
    fs_cfg = cfg.get("drive_path", {})
    fp, free = free_space(flat, fs_cfg)
    floor_fp = Footprint(np.vstack([np.asarray(whole.vertices)[:, :2], base_xy]), cc.get("floor_cell_m", 0.1), margin=cc.get("floor_margin_m", 0.3))
    # 보이는 바닥 정점 xy · 색: 받침 바닥 색 · 구멍 판 색. 저장해 두어 보정 단계가 판만 더할 때(--patch-only) 같은 값을 씀 (통합 기록 R16)
    pts, cols = save_floor_samples(os.path.join(out, "floor_samples.npz"), *floor_samples(visuals, materials, cc.get("floor_band_m", 0.03), ground))
    if cc.get("floor_fill", True):                              # 보이는 바닥 받침: 스캔 바닥 아래 한 장 (스캔 가장자리 · 벽 밑 틈 · 바닥 구멍이 하얗게 비치지 않게)
        fill = floor_fp.plane(-cc.get("floor_fill_depth_m", 0.02), ground=ground)   # 스캔 바닥이 몇 mm 출렁여도 뚫고 나오지 않게 2 cm 아래
        fill.paint_uniform_color(np.median(cols, axis=0) if len(cols) else np.array([0.5, 0.5, 0.5]))   # = floor_color
        visuals["FloorFill"] = fill
    fpc, pp = cfg.get("floor_patch") or {}, os.path.join(out, "floor_patch.ply")
    if os.path.exists(pp):                                      # 전에 만든 판이 다음 진단에 섞이지 않게
        os.remove(pp)
    if fpc.get("mask_file"):                                    # 보이는 바닥 구멍을 둘레 바닥 색 판으로 (scan2sim 보정 단계가 칸을 고름, 통합 기록 R9). 충돌은 그대로
        patch, n = floor_patch_from_mask(os.path.join(here, fpc["mask_file"]), ground, fpc.get("depth_m", 0.005), pts, cols)
        if n:
            visuals["FloorPatch"] = patch
            o3d.io.write_triangle_mesh(pp, patch)              # 진단이 보이는 바닥으로 셈
        report["floor_patch"] = dict(cells=n, color_samples=len(pts), depth_m=fpc.get("depth_m", 0.005))
        print(f"      보이는 바닥 구멍 판: 칸 {n:,} (바닥 {fpc.get('depth_m', 0.005) * 100:.1f} cm 아래 · 색 = 둘레 스캔 바닥 정점 {len(pts):,}개에서)")
    if cc.get("boundary_height_m", 2.0) > 0:
        colliders["Boundary"] = floor_fp.walls(cc.get("boundary_height_m", 2.0), ground=ground, below=0.5 if ground is not None else 0.0)
    xy = skeleton_path(fp, free, fs_cfg)                        # 경로 · visual.ply · transform.json 을 먼저 (충돌 프로세스와 겹침)
    import threading
    vis_th = threading.Thread(target=o3d.io.write_triangle_mesh, args=(os.path.join(out, "visual.ply"), whole), name="write-visual")
    vis_th.start()                                              # visual.ply(수백 MB) 쓰기를 충돌 기다림 · USD 쓰기와 겹침 — 디스크 쓰기끼리라 내용은 같음 (experiments/engine_speed 5 장)
    T = M @ (Y_UP_TO_Z_UP if inp.get("up", "y") == "y" else np.eye(4)) @ np.diag([float(inp.get("scale", 1.0))] * 3 + [1.0])
    json.dump(dict(T_input_to_scene=T.tolist(), note=("GLB 원본 좌표 (glTF Y-up)" if inp.get("up", "y") == "y" else "입력 메쉬 좌표 (Z-up 그대로)") + " → 씬 (Z-up, 바닥 z 0, m)"),
              open(os.path.join(out, "transform.json"), "w", encoding="utf-8"), indent=1)
    cv_, ct_, n_floor, n_below = get_col()
    col = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(cv_), o3d.utility.Vector3iVector(ct_))
    if ground is not None:                                      # 편 것을 다시 바닥 높이로
        cv = np.asarray(col.vertices).copy()
        cv[:, 2] += ground.height(cv[:, :2])
        col.vertices = o3d.utility.Vector3dVector(cv)
    colliders["Collision"] = col + floor_fp.plane(0.0, ground=ground) if cc.get("flat_floor", True) else col
    colliders = {k: colliders[k] for k in ("Collision", "Boundary") if k in colliders}   # prim 차례는 전과 같게 (Collision 먼저)
    report["collision"] = dict(object_tris=len(col.triangles), scan_floor_tris_removed=n_floor if cc.get("flat_floor", True) else 0, below_floor_tris_removed=n_below if cc.get("flat_floor", True) else 0,
                               floor_area_m2=round(floor_fp.area(), 1), boundary_height_m=cc.get("boundary_height_m", 2.0))
    print(f"[4/5] 충돌: 물체 삼각형 {len(col.triangles):,} (스캔 바닥 {report['collision']['scan_floor_tris_removed']:,} 빼고)"
          f" + 평평한 바닥 {report['collision']['floor_area_m2']} m² · 경계벽 {report['collision']['boundary_height_m']} m")

    h = fs_cfg.get("camera_height_m", 0.3)
    poses = path_poses(xy, h)
    if ground is not None and len(xy):
        for P, z in zip(poses, ground.height(xy)):
            P[2, 3] += z
    W, H, fov = 640, 480, 90.0
    fx = W / 2 / np.tan(np.radians(fov / 2))
    json.dump(dict(note="GLB 입력 — 바닥 빈 곳 뼈대로 만든 가상 경로 (실제 촬영 경로 아님)", camera_height_m=h,
                   intrinsic=dict(width=W, height=H, fx=fx, fy=fx, cx=W / 2, cy=H / 2), poses=[P.tolist() for P in poses]),
              open(os.path.join(out, "drive_path.json"), "w", encoding="utf-8"))
    report["drive_path"] = dict(points=len(xy), free_area_m2=round(float(free.sum()) * fp.cell ** 2, 1),
                                clearance_m=fs_cfg.get("clearance_m", 0.3))
    print(f"      가상 주행 경로: {len(xy)}점 (물체에서 {fs_cfg.get('clearance_m', 0.4)} m 떨어진 빈 바닥 {report['drive_path']['free_area_m2']} m²)")

    info = dict(source="glb", name=cfg["name"], built=time.strftime("%Y-%m-%d"))
    scene_path, mesh_path = write_scene(usd_dir, cfg["name"], visuals, colliders, info=info,
                                        double_sided=tuple(cfg.get("usd", {}).get("double_sided", ["Visual"])) + tuple(visuals), materials=materials)
    vis_th.join()
    if bm:
        add_base_prims(mesh_path, os.path.expanduser(bm["usd"]), bm["prims"], bm.get("drop_m", 0.04))
        report["base_map"] = dict(prims=bm["prims"], drop_m=bm.get("drop_m", 0.04))
        print(f"      기준 맵에서 가져옴: {' · '.join(bm['prims'])} ({bm.get('drop_m', 0.04) * 100:.0f} cm 내림)")
        if bm.get("match_color"):
            gain = match_base_color(mesh_path, bm["prims"][0], visuals, materials, ground, cc.get("floor_band_m", 0.03),
                                    mode="overlap" if bm["match_color"] == "overlap" else "holes")
            report["base_map"]["color_gain"] = gain
            print(f"      기준 바닥 색을 스캔 바닥에 맞춤: 채널 배율 {gain}")
    problems, counts = verify_scene(scene_path, mesh_path)
    report["usd"] = dict(scene=scene_path, mesh=mesh_path, mesh_mb=round(os.path.getsize(mesh_path) / 1e6, 2), problems=problems, prims=counts)
    report["seconds"] = round(time.time() - t0, 1)
    json.dump(report, open(os.path.join(out, "report.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    print(f"[5/5] USD: {scene_path} (+ 메쉬 {report['usd']['mesh_mb']} MB) | {'검증 통과' if not problems else '문제: ' + '; '.join(problems)}")
    print(f"      완료 {report['seconds']}s → {os.path.join(out, 'report.json')}")
    if problems:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
