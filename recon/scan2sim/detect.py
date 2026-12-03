"""입력 판별: 무엇이 들어왔는지(GLB · B 형식 맵 폴더 · 녹화 파일)와 장면의 형태(천장 · 바닥)를 스스로 알아내 빌드 설정을 만든다."""
import glob
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RECON = os.path.dirname(HERE)
TEMPLATES = os.path.join(RECON, "configs", "templates")


def kind_of(path):
    """→ 'glb' | 'map_folder' | 'stray' | 'bag' | None"""
    from . import stray
    if stray.find_capture(path):
        return "stray"
    if os.path.isfile(path):
        ext = os.path.splitext(path)[1].lower()
        return "glb" if ext in (".glb", ".gltf") else "bag" if ext in (".mcap", ".db3", ".bag") else None
    if os.path.isdir(path):
        if os.path.isdir(os.path.join(path, "keyframes")) and glob.glob(os.path.join(path, "trajectory*camera_optical.txt")):
            return "map_folder"
        if glob.glob(os.path.join(path, "*.mcap")) or os.path.exists(os.path.join(path, "metadata.yaml")):
            return "bag"
        g = glob.glob(os.path.join(path, "*.glb"))
        if len(g) == 1:
            return "glb"
    return None


def display_name(s, limit=120):
    """보고서에 적을 입력 이름 (서버가 넘기는 올린 파일의 원래 이름 — 사용자가 정한 글자라 믿지 않음): 경로를 떼고, 줄바꿈 · 제어 문자와
    마크다운 표 · 코드 · 링크를 깨는 글자를 빼고, limit 자로 자름. 남는 것이 없으면 None."""
    s = os.path.basename(str(s).replace("\\", "/").rstrip("/"))
    s = "".join(ch for ch in s if ch.isprintable() and ch not in "`|<>[]").strip()
    return s[:limit] or None


def safe_name(path):
    s = re.sub(r"[^A-Za-z0-9_]", "_", os.path.splitext(os.path.basename(os.path.normpath(path)))[0]).strip("_") or "scene"
    return ("m_" + s if s[0].isdigit() else s).lower()


def _platform(cen, area, up, lo, c, z_lo=0.15, z_hi=0.6, band=0.04, min_m2=2.0, gap_lo=0.10, max_gap=0.2, min_rest=0.9, max_under=0.2, tries=3):
    """바닥 위 z_lo ~ z_hi 에 넓고 평평한 한 높이의 단(교단 등)이 있고, 높이 퍼짐이 그 단 하나 때문인지 (통합 기록 R25 ②, B 12/1 시험).
    ① 위 향한 면 넓이를 1 cm 칸으로 쌓아 ±band 창의 합이 큰 높이부터 tries 개까지 차례로 본다 (의자 앉는 면이 단보다 넓은 방).
       높이는 그 창 안 면들의 넓이 가중 평균으로 다시 잡음.
    ② 그 높이(±band)의 면이 덮은 c 칸을 3×3 칸(0.75 m)으로 열기(opening) — 의자 앉는 면 · 책상처럼 좁은 것은 지워짐 — 한 뒤 min_m2 이상인 덩어리만 단.
    ③ 단 아래 바닥이 안 보임: 단 칸(가장자리 한 칸 뺌) 가운데 바닥 높이(±5 cm) 면도 있는 칸이 max_under 이하. 촬영 중 높이가 틀어져 바닥이 한 겹 더 찍힌 것은 아래에 바닥이 겹쳐 보여 걸림.
    ④ 턱이 뚜렷함: 바닥과 단 사이(gap_lo ~ 단 − band)의 위 향한 면이 단 넓이의 max_gap 이하 (인문대 2층처럼 6 ~ 15 cm 에 넓게 퍼진 것은 걸림).
    ⑤ 단을 빼면 바닥 근처(±35 cm) 위 향한 면의 min_rest 이상이 한 높이(±7 cm). 남은 7 ~ 10 cm 겹은 평평한 틀의 low_h_m 0.10 이 충돌에서 지움 (config_glb).
    → 받아들인 단 dict, 없으면 처음 찾은 덩어리의 dict(accepted False) 또는 None"""
    from scipy import ndimage
    z = cen[:, 2]
    low = up & (z > -0.6) & (z < 0.6)
    cand = low & (z >= z_lo - 0.005) & (z < z_hi + 0.005)
    if not cand.any():
        return None
    edges = np.arange(z_lo, z_hi + 1e-9, 0.01)
    h, _ = np.histogram(z[cand], bins=np.r_[edges - 0.005, edges[-1] + 0.005], weights=area[cand])
    k = int(round(band / 0.01))
    win = np.convolve(h, np.ones(2 * k + 1), mode="same")
    fl = up & (np.abs(z) < 0.05)
    fij = np.floor((cen[fl, :2] - lo) / c).astype(int)
    near_all = up & (np.abs(z) < 0.35)
    first, tried = None, []
    for i in np.argsort(-win, kind="stable"):
        if len(tried) >= tries or win[i] <= 0:
            break
        z0 = float(edges[i])
        if any(abs(z0 - t) <= 2 * band for t in tried):
            continue
        tried.append(z0)
        w0 = low & (np.abs(z - z0) <= band)
        if not w0.any():
            continue
        zp = float(np.average(z[w0], weights=area[w0]))
        sel = low & (np.abs(z - zp) <= band)
        if not sel.any():
            continue
        ij = np.floor((cen[sel, :2] - lo) / c).astype(int)
        g = np.zeros(ij.max(0) + 1, bool)
        g[ij[:, 0], ij[:, 1]] = True
        lab, n = ndimage.label(ndimage.binary_opening(g, structure=np.ones((3, 3), bool)))
        if not n:
            continue
        keep = np.flatnonzero(np.bincount(lab.ravel())[1:] * c * c >= min_m2) + 1
        if not len(keep):
            continue
        ok = np.isin(lab, keep)
        pm = np.zeros(len(cen), bool)
        pm[np.flatnonzero(sel)[ok[ij[:, 0], ij[:, 1]]]] = True
        pa = float(area[pm].sum())
        inside = (fij[:, 0] < g.shape[0]) & (fij[:, 1] < g.shape[1])
        fg = np.zeros(g.shape, bool)
        fg[fij[inside, 0], fij[inside, 1]] = True
        core = ndimage.binary_erosion(ok)                       # 가장자리 한 칸은 빼고 셈 — 단 가장자리 칸에는 바로 옆 바닥이 같이 들어감
        core = core if core.any() else ok
        under = float((core & fg).sum() / max(core.sum(), 1))
        gap = float(area[low & (z > gap_lo) & (z < zp - band)].sum())
        near = near_all & ~pm
        rest = float(area[near & (np.abs(z) < 0.07)].sum() / max(area[near].sum(), 1e-9))
        out = dict(height_m=round(zp, 3), area_m2=round(float(ok.sum()) * c * c, 1), pieces=int(len(keep)), under_floor_pct=round(100 * under, 1),
                   gap_pct=round(100 * gap / max(pa, 1e-9), 1), rest_main_pct=round(100 * rest, 1))
        out["accepted"] = bool(under <= max_under and gap <= max_gap * pa and rest >= min_rest)
        if out["accepted"]:
            return out
        first = first or out
    return first


def profile_glb(path, up="y"):
    """GLB(또는 형상 메쉬 ply)를 읽어 장면 형태를 잰다 (수평을 맞춘 뒤): 범위 · 바닥 기울기와 평평함 · 천장 덮음. up = 파일에서 위쪽 축. → dict"""
    import sys
    sys.path.insert(0, os.path.join(RECON, "pipeline"))
    from glb_to_usd import find_floor, load_parts, merged
    parts = load_parts(path, up)
    w = merged(parts)
    M, st = find_floor(w, {})
    w.transform(M)
    w.compute_triangle_normals()
    v, t, n = np.asarray(w.vertices), np.asarray(w.triangles), np.asarray(w.triangle_normals)
    cen = v[t].mean(1)
    area = 0.5 * np.linalg.norm(np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]), axis=1)
    c = 0.25
    lo = v[:, :2].min(0)

    def cover(sel):                                             # 위에서 본 0.25 m 칸으로 덮은 넓이
        ij = np.unique(np.floor((cen[sel, :2] - lo) / c).astype(int), axis=0)
        return len(ij) * c * c, ij
    up = n[:, 2] > 0.9
    floor = up & (np.abs(cen[:, 2]) < 0.15)
    fa, fij = cover(floor)
    ceil = (n[:, 2] < -0.8) & (cen[:, 2] > 1.8)
    ca, cij = cover(ceil)
    over = len(set(map(tuple, fij)) & set(map(tuple, cij))) * c * c   # 바닥 위에 천장이 있는 넓이
    low = up & (cen[:, 2] > -0.6) & (cen[:, 2] < 0.6)
    z = cen[low, 2]
    zw = area[low]
    o = np.argsort(z)
    cw = np.cumsum(zw[o]) / zw.sum()
    spread = float(z[o][np.searchsorted(cw, 0.95)] - z[o][np.searchsorted(cw, 0.05)])
    # 퍼짐이 단(교단 등) 하나 때문이면 평평한 틀로 둔다 — 굴곡 바닥 틀은 0.5 m 칸 바닥 높이 지도를 이어 21 cm 턱을 2 m 경사로로 만들고
    # 지도에서 단이 빈 칸이 됨 (통합 기록 R25, 복지관 4층). 평평한 틀이면 단은 형상 그대로 충돌에 남아 장애물
    plat = _platform(cen, area, up, lo, c) if spread >= 0.12 else None
    # 가장 넓은 바닥 층(±7 cm)이 바닥 근처(±35 cm) 위 향한 면에서 차지하는 비율 — 왜 평평하지 않은지 가리는 데 씀.
    # 경사 · 굴곡이면 낮고, 평평한 바닥의 일부가 다른 높이로 찍힌 것(촬영 중 자세가 위아래로 틀어짐 — 방 촬영본 11.24: 퍼짐 0.217 m, 비율 84%)이면 높음.
    # 어느 쪽이든 충돌 바닥은 스캔 바닥 높이를 따라 깖: 평평한 한 장으로 깔면 5~12 cm 높게 찍힌 구역이 장애물로 남아 빈 바닥이 61 → 38 m² 로 줄었음
    near = up & (np.abs(cen[:, 2]) < 0.35)
    share = float(area[up & (np.abs(cen[:, 2]) < 0.07)].sum() / max(area[near].sum(), 1e-9))
    ext = np.ptp(v, axis=0)
    return dict(parts=len(parts), textured=sum(p[2] is not None for p in parts), triangles=int(len(t)), extent_m=np.round(ext, 2).tolist(),
                floor_tilt_deg=st["floor_tilt_deg"], floor_area_m2=round(fa, 1), floor_spread_m=round(spread, 3), floor_main_share_pct=round(100 * share, 1), floor_flat=bool(spread < 0.12 or (plat or {}).get("accepted", False)), floor_platform=plat,
                ceiling_area_m2=round(ca, 1), ceiling_over_floor_pct=round(100 * over / max(fa, 1e-6), 1), has_ceiling=bool(over / max(fa, 1e-6) > 0.3),
                wall_top_m=round(float(np.percentile(v[:, 2], 98)), 2))


def profile_map_folder(path):
    """B 형식 맵 폴더: 주 묶음 · 보조 묶음(keyframes_<이름> ↔ trajectory_<이름>_camera_optical.txt) · 형상 메쉬를 찾는다. → dict"""
    main = os.path.join(path, "trajectory_camera_optical.txt")
    extra = []
    for d in sorted(glob.glob(os.path.join(path, "keyframes_*"))):
        nm = os.path.basename(d)[len("keyframes_"):]
        if os.path.exists(os.path.join(path, f"trajectory_{nm}_camera_optical.txt")):
            extra.append(nm)
    mesh = sorted(glob.glob(os.path.join(path, "geometry*.ply")))
    n_main = len(glob.glob(os.path.join(path, "keyframes", "rgb", "*")))
    n_pose = sum(1 for ln in open(main, encoding="utf-8") if ln.strip() and not ln.startswith("#")) if os.path.exists(main) else 0
    return dict(main_keyframes=n_main, main_poses=n_pose, extra_sets=extra, geometry_mesh=os.path.basename(mesh[0]) if mesh else None,
                has_validation=os.path.isdir(os.path.join(path, "validation")))


def config_glb(path, name, build_dir, prof, up="y"):
    """GLB 용 빌드 설정(yaml 문자열). 실내 · 평평한 바닥이 기본, 바닥이 평평하지 않으면 스캔 바닥 높이 지도."""
    L = [f"# scan2sim 이 자동으로 만든 설정 — 입력 {os.path.basename(path)}",
         f"base: {os.path.join(TEMPLATES, 'polycam_glb.yaml').replace(os.sep, '/')}", f"name: {name}", f"out: {build_dir.replace(os.sep, '/')}",
         "input:", f"  root: {os.path.dirname(os.path.abspath(path)).replace(os.sep, '/')}", f"  mesh: {os.path.basename(path)}"] + ([f"  up: {up}"] if up != "y" else []) + [
         "orient:", "  origin: center",
         # 충돌 물체 삼각형 15만 (11.26, 통합 기록 R22 — B 측정: 10만 대비 물체 표면 ↔ 충돌 거리 95% 1.39 → 0.92 cm · 최대 24 → 14 cm, USD +1 MB, 시간 같음).
         # 라이다는 보이는 형상을 보고 지도는 충돌로 만들므로 둘이 가까운 쪽이 낫다. 스캔 바닥은 줄이기 전에 빼므로 바닥이 이 예산을 먹지 않음
         "collision:", "  tris: 150000", "  floor_margin_m: 0.0"]
    if prof["floor_flat"] and (prof.get("floor_platform") or {}).get("accepted"):
        # 단(교단 등) 때문에 퍼짐이 컸던 방 (R25 ②b): 평평한 틀 + 바닥 위 10 cm 아래는 충돌에서 지움 — 굴곡 틀과 같은 문턱이라 촬영 중
        # 높이가 틀어져 5 cm 쯤 위로 한 겹 더 찍힌 바닥이 충돌 두 겹 · 장애물로 남지 않음. 단(15 cm 넘음)은 10 cm 위가 남아 장애물
        L += ["  floor_band_m: 0.05", "  low_h_m: 0.10", "  min_cluster_tris_after: 100"]
    elif prof["floor_flat"]:
        # below_floor_m: 평평한 충돌 바닥보다 5 cm 넘게 아래로 꺼진 조각을 충돌에서 뺌 — 남기면 Nav2 지도에 가짜 장애물 (통합 기록 R24). 다른 두 틀은 low_h_m 이 이미 지움
        L += ["  floor_band_m: 0.05", "  below_floor_m: 0.05"]
    else:                                                       # 경사 · 굴곡 있는 바닥 (실외 등): 스캔으로 바닥 높이 지도
        L += ["  ground: scan", "  ground_cell_m: 0.5", "  ground_band_m: 0.2", "  floor_band_m: 0.08", "  low_h_m: 0.10", "  min_cluster_tris_after: 100", "  floor_fill_depth_m: 0.05"]
    if prof["has_ceiling"]:
        L += ["preview:", "  args: [--ray-top, 1.0]"]
    else:
        L += ["clean:", "  float_h_m: 0.3", "  float_max_tris: 20000"]
    return "\n".join(L) + "\n"


def config_map_folder(path, name, build_dir, prof):
    """B 형식 맵 폴더용 빌드 설정(yaml 문자열) — 실내 틀 + 찾은 묶음. 벽 처리 값은 복도에서 맞춘 것(다른 실내에서는 확인 안 됨)."""
    root = os.path.abspath(path).replace(os.sep, "/")
    L = [f"# scan2sim 이 자동으로 만든 설정 — 입력 {os.path.basename(os.path.normpath(path))}",
         f"base: {os.path.join(TEMPLATES, 'indoor_rtabmap.yaml').replace(os.sep, '/')}", f"name: {name}", f"out: {build_dir.replace(os.sep, '/')}",
         "input:", f"  root: {root}", "  keyframes: keyframes", "  poses: trajectory_camera_optical.txt"]
    if prof["geometry_mesh"]:
        L += ["geometry:", f"  mesh: {prof['geometry_mesh']}"]
    if prof["extra_sets"]:
        L += ["colorize:", "  extra_inputs:"]
        for nm in prof["extra_sets"]:
            L += [f"    - name: {nm}", f"      input: {{format: rtabmap_keyframes, root: {root}, keyframes: keyframes_{nm}, poses: trajectory_{nm}_camera_optical.txt, depth_scale: 1000.0}}"]
    L += ["walls:", "  dist_m: 0.08", "  min_normal_cos: 0.5", "  sheet: true", "  min_area_m2: 3.0", "  depth_tol_m: 0.08",
          "usd:", "  double_sided: [Visual, Wall0, Wall1, Wall2, Wall3, Wall4, Wall5, Wall6, Wall7, Wall8, Wall9, Wall10, Wall11]"]
    return "\n".join(L) + "\n"
