"""공중에 떠 있는 조각 지우기: '아무것도 공중에 떠 있지 않다'는 것만 씀.
python vt_floaters.py <작업> <vt 출력(바탕)> <새 출력> [--gap=0.04] [--max=0.10] [--big=0.25] [--zmin=0.60] [--dry]
남아 있는 원래 메쉬를 이어진 덩어리로 나눔 → 넓이 big 넘는 덩어리 · 판 · 덧붙인 면 · 바닥 메움은 '받침'.
작은 덩어리는 받침에서 gap 안이면 붙은 것, 붙은 덩어리에서 gap 안이면 그것도 붙은 것(끊긴 다리 토막이 줄지어 바닥이나 의자에 닿으면 남음).
어디에도 닿지 않는 덩어리 무리는 떠 있는 것 → 무리의 넓이 합이 max 보다 작고 바닥에서 zmin 넘게 높이 있으면 지움(넓으면 받침이 안 찍힌 물건일 수 있어 남김 · 낮은 것은 끊긴 의자 다리 토막이라 남김).
앞서의 vt_debris.py 는 넓이만 보고 지워서(붙어 있는 다리 토막까지) 사용자가 "아까 것이 낫다"고 했다 — 여기서는 붙어 있는 것은 아무리 작아도 건드리지 않는다."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, open3d as o3d, vtc, vt
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; GAP, MAXA, BIG, ZMIN, DRY = opt("gap", 0.04), opt("max", 0.10), opt("big", 0.25), opt("zmin", 0.60), "--dry" in sys.argv; t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); keep = np.flatnonzero(~drop)
m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F[keep])); cl, cn, ca = m.cluster_connected_triangles(); cl, ca = np.asarray(cl), np.asarray(ca); nc = len(ca)
def tri_points(v, f, step=0.03):                                # 삼각형 위에 step 간격쯤으로 찍은 점 (판은 삼각형이 커서 꼭짓점만으로는 모자람)
    a, b, d = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]; L = np.maximum(np.linalg.norm(b - a, axis=1), np.linalg.norm(d - a, axis=1)); k = np.clip(np.ceil(L / step).astype(int), 1, 60); P = [a, b, d]
    for kk in np.unique(k):
        if kk == 1: continue
        mm = k == kk; i, j = np.meshgrid(np.arange(kk + 1), np.arange(kk + 1)); ok = i + j <= kk; u, w = (i[ok] / kk)[None, :, None], (j[ok] / kk)[None, :, None]; P.append((a[mm][:, None] * (1 - u - w) + b[mm][:, None] * u + d[mm][:, None] * w).reshape(-1, 3))
    return np.vstack(P)
big = ca >= BIG; sup = [c[keep][big[cl]]]
for p in sorted(glob.glob(os.path.join(src, "sheet_*.npz")) + glob.glob(os.path.join(src, "extra_*.npz"))): s = np.load(p); sup.append(tri_points(s["v"].astype(np.float64), s["f"]))
for k_ in ("FloorFill", "FloorPatch"):
    if k_ in G: sup.append(tri_points(G[k_][0].astype(np.float64), G[k_][1], 0.05))
T = cKDTree(np.vstack(sup)); sm = np.flatnonzero(~big[cl]); P = c[keep][sm]; comp = cl[sm]                    # 작은 덩어리의 면들
att = np.zeros(nc, bool); att[big] = True; near = T.query(P, distance_upper_bound=GAP)[0] < GAP; att[np.unique(comp[near])] = True
pr = cKDTree(P).query_pairs(GAP, output_type="ndarray"); a_, b_ = comp[pr[:, 0]], comp[pr[:, 1]]; mm = a_ != b_; g = coo_matrix((np.ones(mm.sum(), bool), (a_[mm], b_[mm])), shape=(nc, nc)); ng, lab = connected_components(g, directed=False)
gatt = np.zeros(ng, bool); np.logical_or.at(gatt, lab, att); garea = np.bincount(lab, weights=ca, minlength=ng); fl = ~gatt[lab] & ~big
zf = float(np.percentile(V[:, 2], 1)); hz = np.zeros(nc); np.add.at(hz, cl, c[keep][:, 2] * ar[keep]); hz = hz / np.maximum(ca, 1e-12) - zf
rm = fl & (garea[lab] < MAXA) & (hz >= ZMIN)          # 좌석 높이 아래는 지우지 않음: 끊긴 의자 다리 · 바퀴 토막이 거기 떠 있다 (처음에 높이를 안 가렸더니 사용자: "의자 다리가 더 없어졌어")
print(f"덩어리 {nc}개 (큰 것 {int(big.sum())}) · 작은 것 가운데 붙은 것 {int((~fl & ~big).sum())}개 {ca[~fl & ~big].sum():.2f} m² · 떠 있는 것 {int(fl.sum())}개 {ca[fl].sum():.2f} m² → 지움 {int(rm.sum())}개 {ca[rm].sum():.2f} m² (남김: 무리가 넓음 {int((fl & ~rm).sum())}개 {ca[fl & ~rm].sum():.2f} m²)")
print("지우는 것의 높이(m) 분포:", {f"{a}~{b}": int(((hz[rm] >= a) & (hz[rm] < b)).sum()) for a, b in ((0, .3), (.3, .8), (.8, 1.5), (1.5, 2.5), (2.5, 9))})
if DRY: sys.exit()
kill = np.zeros(len(F), bool); kill[keep[rm[cl]]] = True
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); np.save(os.path.join(out, "visual_drop.npy"), drop | kill)
res["floaters"] = dict(gap=GAP, max_area=MAXA, removed=int(rm.sum()), removed_m2=round(float(ca[rm].sum()), 2), kept_floating=int((fl & ~rm).sum()), faces=int(kill.sum()), s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
