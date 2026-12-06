"""보이는 메쉬의 작은 구멍 메우기 — 보이는 부분만 (충돌 · Nav2 지도 · 결함 진단은 그대로).

    cd recon
    python -m scan2sim.visual_fill <…_mesh.usdc> [--max-diam 0.2] [--dry]

아이폰 촬영 메쉬에는 깊이가 안 잡힌 자리가 작은 구멍으로 남아, 로봇 카메라에 뒤 배경이 하얗게 비친다.
이 모듈은 USD 의 보이는 정점 색 prim 에서 **닫힌 작은 구멍 테두리**를 찾아 삼각형으로 막고, 그 면을 새 prim `HoleFill` 로 더한다.

- 고치는 파일은 묶음(bundle/usd)의 메쉬 .usdc 하나. build/ 의 USD · visual.ply · mesh_raw.ply 는 건드리지 않는다
  (진단 · 보정 · 지도는 그 파일들로 이미 끝난 뒤에 부른다 — stages.s_bundle).
- 원래 prim 의 점 · 면은 그대로 두고 새 prim 만 더한다. 다시 부르면 먼저 지우고 새로 만든다.
- 색은 구멍 테두리 정점의 색을 그대로 이어 받는다 (면 안에서는 렌더러가 섞음).
- 무작위를 쓰지 않는다 — 같은 입력이면 같은 결과.

메우는 조건 (모두 만족):
- 테두리가 닫힌 고리 하나이고, 고리의 어느 정점도 다른 테두리와 닿지 않음
- 가장 긴 지름 ≤ max_diam_m (기본 0.20 m) · 넓이 ≤ max_area_m2 (기본 0.05 m²)
- 고리가 **구멍**임 (떨어져 나온 작은 조각의 바깥 테두리가 아님 — 면의 방향으로 가름)
- 고리가 한 평면에 가까움 (평면에서 벗어난 정도 ≤ 지름의 flat_ratio)
"""
import argparse
import json
import time

import numpy as np

NAME = "HoleFill"
SKIP_PRIMS = ("FloorFill", "FloorPatch", "Boundary", "Collision", "Backdrop", NAME)
MAX_DIAM_M, MAX_AREA_M2, FLAT_RATIO, MAX_LOOP_VERTS = 0.20, 0.05, 0.35, 400


def boundary_loops(f, n_vert):
    """삼각형 (m, 3) → 테두리 반쪽 모서리. → (a, b, face, comp, n_comp, bad)
    a → b 는 면이 도는 방향의 테두리 모서리, face 는 그 면, comp 는 이어진 테두리 묶음 번호,
    bad[k] = 그 묶음에 테두리 모서리가 둘 넘게 만나는 정점이 있음 (고리 하나로 못 따라감)."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    a = np.concatenate([f[:, 0], f[:, 1], f[:, 2]]).astype(np.int64)
    b = np.concatenate([f[:, 1], f[:, 2], f[:, 0]]).astype(np.int64)
    face = np.tile(np.arange(len(f), dtype=np.int64), 3)
    key, rev = a * n_vert + b, b * n_vert + a
    on = ~np.isin(key, rev)                                     # 반대 방향 모서리가 없으면 테두리
    # 같은 방향 모서리가 두 번 나오는(면이 겹친) 자리는 테두리로 보지 않음 — 정리 단계에서 지워져 있어야 하지만 방어
    uk, cnt = np.unique(key, return_counts=True)
    on &= ~np.isin(key, uk[cnt > 1])
    a, b, face = a[on], b[on], face[on]
    if len(a) == 0:
        return a, b, face, np.zeros(0, np.int64), 0, np.zeros(0, bool)
    verts, inv = np.unique(np.concatenate([a, b]), return_inverse=True)
    ia, ib = inv[:len(a)], inv[len(a):]
    n_comp, lab = connected_components(coo_matrix((np.ones(len(a), np.int8), (ia, ib)), shape=(len(verts), len(verts))), directed=False)
    comp = lab[ia]
    out_deg = np.bincount(ia, minlength=len(verts))
    in_deg = np.bincount(ib, minlength=len(verts))
    bad = np.zeros(n_comp, bool)
    bad[np.unique(lab[(out_deg != 1) | (in_deg != 1)])] = True
    return a, b, face, comp, n_comp, bad


def _ears(P):
    """평면 다각형(반시계, (n, 2)) → 삼각형 번호 목록. 귀 자르기. 못 자르면 None.
    한 줄에 놓인 정점이 많은 격자 메쉬의 구멍에서도 되게: 귀 삼각형의 변 위에 다른 정점이 걸쳐 있으면 그 귀는 자르지 않는다
    (그대로 자르면 남은 다각형이 한 줄로 찌그러짐). 그렇게 해서 자를 귀가 없을 때만 변 위의 점을 허용한다."""
    n = len(P)
    idx = list(range(n))
    tris = []
    scale = float(np.ptp(P, axis=0).max()) or 1.0
    eps = 1e-9 * scale * scale
    while len(idx) > 3:
        m = len(idx)
        I = np.array(idx)
        prev, cur, nxt = P[np.roll(I, 1)], P[I], P[np.roll(I, -1)]
        turn = (cur[:, 0] - prev[:, 0]) * (nxt[:, 1] - prev[:, 1]) - (cur[:, 1] - prev[:, 1]) * (nxt[:, 0] - prev[:, 0])
        cut = None
        for tol in (-eps, eps):                                 # 먼저 변 위의 점도 막는 것으로, 없으면 안쪽 점만 막는 것으로
            for k in np.flatnonzero(turn > eps):                # 볼록한 꼭짓점만 귀 후보 (번호 순 — 같은 입력이면 같은 결과)
                i, j, l = idx[k - 1], idx[k], idx[(k + 1) % m]
                Q = P[[q for q in idx if q != i and q != j and q != l]]
                c1 = (P[j, 0] - P[i, 0]) * (Q[:, 1] - P[i, 1]) - (P[j, 1] - P[i, 1]) * (Q[:, 0] - P[i, 0])
                c2 = (P[l, 0] - P[j, 0]) * (Q[:, 1] - P[j, 1]) - (P[l, 1] - P[j, 1]) * (Q[:, 0] - P[j, 0])
                c3 = (P[i, 0] - P[l, 0]) * (Q[:, 1] - P[l, 1]) - (P[i, 1] - P[l, 1]) * (Q[:, 0] - P[l, 0])
                if ((c1 > tol) & (c2 > tol) & (c3 > tol)).any():
                    continue
                cut = k
                tris.append((i, j, l))
                break
            if cut is not None:
                break
        if cut is None:
            return None
        idx.pop(cut)
    i, j, l = idx
    if (P[j, 0] - P[i, 0]) * (P[l, 1] - P[i, 1]) - (P[j, 1] - P[i, 1]) * (P[l, 0] - P[i, 0]) > eps:   # 마지막 셋이 한 줄이면 넓이 0 — 버림
        tris.append((i, j, l))
    return tris


def fill_small(v, f, col=None, max_diam_m=MAX_DIAM_M, max_area_m2=MAX_AREA_M2, flat_ratio=FLAT_RATIO):
    """작은 구멍을 막는 면. → (pv, pf, pc, stats). pv · pf · pc 는 새 prim 의 점 · 삼각형 · 색 (구멍이 없으면 길이 0).
    v (n, 3) · f (m, 3) · col (n, 3) 또는 None. 원래 배열은 바꾸지 않는다."""
    v = np.asarray(v, np.float64)
    f = np.asarray(f, np.int64)
    st = dict(boundary_edges=0, loops=0, filled=0, area_m2=0.0, skipped=dict(tangled=0, big=0, island=0, bent=0, degenerate=0), fan=0)
    empty = (np.zeros((0, 3)), np.zeros((0, 3), np.int64), np.zeros((0, 3)), st)
    if len(f) == 0:
        return empty
    a, b, face, comp, n_comp, bad = boundary_loops(f, len(v))
    st["boundary_edges"], st["loops"] = int(len(a)), int(n_comp)
    if n_comp == 0:
        return empty
    size = np.bincount(comp, minlength=n_comp)
    lo = np.full((n_comp, 3), np.inf)
    hi = np.full((n_comp, 3), -np.inf)
    np.minimum.at(lo, comp, v[a])
    np.maximum.at(hi, comp, v[a])
    diag = np.linalg.norm(hi - lo, axis=1)
    small = (size >= 3) & (size <= MAX_LOOP_VERTS) & (diag <= max_diam_m * 1.75)   # 상자 대각선으로 먼저 거름 (지름은 아래에서 다시 잼)
    st["skipped"]["big"] = int((~small).sum())
    st["skipped"]["tangled"] = int((small & bad).sum())
    cand = np.flatnonzero(small & ~bad)
    if len(cand) == 0:
        return empty
    fn = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])     # 면 법선 (넓이 가중)
    order = np.argsort(comp, kind="stable")
    start = np.searchsorted(comp[order], np.arange(n_comp + 1))
    pv, pf, pc, base = [], [], [], 0
    for c in cand:                                              # 묶음 번호 순 — 같은 입력이면 같은 결과
        e = order[start[c]:start[c + 1]]
        nxt = dict(zip(a[e].tolist(), b[e].tolist()))
        v0 = int(a[e].min())
        ring, cur = [v0], nxt[v0]
        while cur != v0 and len(ring) <= len(e):
            ring.append(cur)
            cur = nxt[cur]
        if cur != v0 or len(ring) != len(e):
            st["skipped"]["tangled"] += 1
            continue
        ring = np.array(ring[::-1])                             # 뒤집음: 막는 면은 테두리 모서리의 반대 방향을 가져야 이웃 면과 같은 쪽을 봄
        P = v[ring]
        cen = P.mean(0)
        n_face = fn[face[e]].sum(0)
        ln = np.linalg.norm(n_face)
        if ln < 1e-12:
            st["skipped"]["degenerate"] += 1
            continue
        n_face /= ln
        R = P - cen
        A = 0.5 * np.cross(R, np.roll(R, -1, axis=0)).sum(0)    # 뒤집은 고리의 넓이 벡터 — 구멍이면 이웃 면과 같은 쪽
        area = float(np.linalg.norm(A))
        if area < 1e-8:
            st["skipped"]["degenerate"] += 1
            continue
        if float(A @ n_face) <= 0.2 * area:                     # 반대쪽이거나 옆으로 섬: 조각의 바깥 테두리이거나 접힌 자리
            st["skipped"]["island"] += 1
            continue
        diam = float(np.sqrt(((P[:, None] - P[None]) ** 2).sum(-1).max()))
        if diam > max_diam_m or area > max_area_m2:
            st["skipped"]["big"] += 1
            continue
        _, _, vt = np.linalg.svd(R, full_matrices=False)
        nrm = vt[2] if vt[2] @ A > 0 else -vt[2]
        if float(np.abs(R @ nrm).max()) > flat_ratio * diam:
            st["skipped"]["bent"] += 1
            continue
        ex = vt[0]
        ey = np.cross(nrm, ex)
        tris = _ears(np.c_[R @ ex, R @ ey])
        C = col[ring] if col is not None else None
        if tris is None:                                        # 귀 자르기가 안 되는 모양 — 가운데 점에서 부채꼴로
            k = len(ring)
            pv.append(np.vstack([P, cen]))
            pf.append(np.c_[np.full(k, k), np.arange(k), (np.arange(k) + 1) % k] + base)
            if C is not None:
                pc.append(np.vstack([C, C.mean(0)]))
            base += k + 1
            st["fan"] += 1
        else:
            pv.append(P)
            pf.append(np.array(tris, np.int64) + base)
            if C is not None:
                pc.append(C)
            base += len(ring)
        st["filled"] += 1
        st["area_m2"] += area
    st["area_m2"] = round(st["area_m2"], 4)
    if not pv:
        return empty
    return np.vstack(pv), np.vstack(pf), (np.vstack(pc) if pc else np.zeros((0, 3))), st


def apply(usd_mesh, dry=False, **opts):
    """USD 메쉬 파일의 보이는 정점 색 prim 에서 작은 구멍을 찾아 HoleFill prim 으로 더함. → dict(prims, loops, filled, area_m2, skipped, seconds)
    사진 텍스처가 묶인 prim · 충돌 · 경계 · 받침 바닥은 보지 않는다. dry=True 면 세기만 하고 파일을 고치지 않는다."""
    import open3d as o3d
    from pxr import Usd, UsdGeom, UsdPhysics, UsdShade
    import os
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "pipeline"))
    from usd_utils import add_mesh
    t0 = time.time()
    st = Usd.Stage.Open(usd_mesh)
    root = st.GetDefaultPrim()
    path = root.GetPath().AppendChild(NAME)
    V, F, C, base = [], [], [], 0
    res = dict(prims=[], loops=0, filled=0, area_m2=0.0, triangles=0, fan=0, skipped=dict(tangled=0, big=0, island=0, bent=0, degenerate=0))
    for p in root.GetChildren():
        if not p.IsA(UsdGeom.Mesh) or p.GetName() in SKIP_PRIMS or p.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if UsdGeom.Imageable(p).ComputeVisibility() == "invisible" or UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]:
            continue
        m = UsdGeom.Mesh(p)
        v = np.array(m.GetPointsAttr().Get(), np.float64)
        f = np.array(m.GetFaceVertexIndicesAttr().Get(), np.int64).reshape(-1, 3)
        dc = UsdGeom.PrimvarsAPI(p).GetPrimvar("displayColor")
        col = np.array(dc.Get(), np.float64) if dc and dc.GetInterpolation() == "vertex" and len(dc.Get() or []) == len(v) else None
        if col is None:
            continue
        pv, pf, pc, s = fill_small(v, f, col, **opts)
        res["prims"].append(p.GetName())
        for k in ("loops", "filled", "fan"):
            res[k] += s[k]
        res["area_m2"] += s["area_m2"]
        for k, n in s["skipped"].items():
            res["skipped"][k] += n
        if len(pf):
            V.append(pv)
            F.append(pf + base)
            C.append(pc)
            base += len(pv)
    res["area_m2"] = round(res["area_m2"], 4)
    if not dry:
        if st.GetPrimAtPath(path):
            st.RemovePrim(path)
        if F:
            mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.vstack(V)), o3d.utility.Vector3iVector(np.vstack(F).astype(np.int32)))
            mesh.vertex_colors = o3d.utility.Vector3dVector(np.clip(np.vstack(C), 0, 1))
            add_mesh(st, path, mesh, double_sided=True, linear_color=False)   # 색은 원래 prim 의 displayColor(이미 선형)를 그대로
            res["triangles"] = int(len(mesh.triangles))
        st.GetRootLayer().Save()
    elif F:
        res["triangles"] = int(sum(len(x) for x in F))
    res["seconds"] = round(time.time() - t0, 1)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="USD 메쉬의 작은 구멍을 막는 면(HoleFill)을 더함 — 보이는 부분만")
    ap.add_argument("usd_mesh")
    ap.add_argument("--max-diam", type=float, default=MAX_DIAM_M, help="메울 구멍의 가장 긴 지름 m (기본 0.20)")
    ap.add_argument("--max-area", type=float, default=MAX_AREA_M2, help="메울 구멍의 넓이 m² (기본 0.05)")
    ap.add_argument("--dry", action="store_true", help="세기만 하고 파일은 그대로")
    a = ap.parse_args()
    print(json.dumps(apply(a.usd_mesh, dry=a.dry, max_diam_m=a.max_diam, max_area_m2=a.max_area), ensure_ascii=False, indent=1))
