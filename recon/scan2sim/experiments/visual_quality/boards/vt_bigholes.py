"""가구(의자 · 책상)에 뚫린 큰 구멍만 메우기.
python vt_bigholes.py <작업> <vt 출력(바탕)> <새 출력> [--min=0.08] [--max=0.60] [--area=0.20] [--dry]
사용자: "의자나 책상에 구멍 너무 큰 것만 좀 메꿀 수 없나." 앞서의 vt_holes.py(지름 20 cm 아래의 작은 구멍을 모두 메움)는 사용자가 "아까 것이 낫다"고 했다 — 그때는
 우리가 판으로 바꾸느라 지운 자리의 가장자리까지 구멍으로 보고 막았다. 여기서는:
 - 판으로 바꾼 자리의 가장자리는 구멍이 아님: 남아 있는 면의 테두리 가운데, 정점의 1/5 넘게가 판 · 덧붙인 면에서 4 cm 안인 것은 뺌
 - 큰 것만: 지름 min ~ max · 넓이 area 아래 · 한 평면에 가까운 것(벗어남 ≤ 지름의 0.35). 한 정점에서 구멍 여럿이 만나는 엉킨 테두리(찢어진 큰 구멍)는 고리 하나씩으로 풀어서 봄
 - 가구에만: 구멍 가운데가 바닥 위 5 cm ~ 1.5 m 이고, 벽 · 바닥 · 천장 판(그 판이 덮은 범위)에서 10 cm 넘게 떨어진 것
막는 면은 테두리 정점을 잇는 삼각형(귀 자르기), 색은 테두리 색의 가운데값 한 색(정점마다의 색을 이으면 줄무늬가 생김). 결과는 정점 색 메쉬 extra_NNN.npz. small_hole_fill.py 의 테두리 찾기 · 귀 자르기를 그대로 씀."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, vtc, small_hole_fill as shf
opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DMIN, DMAX, AMAX, DRY = opt("min", 0.08), opt("max", 0.60), opt("area", 0.20), "--dry" in sys.argv; t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; drop = np.load(os.path.join(src, "visual_drop.npy")); res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); v = V.astype(np.float64)
fl = [s for s in res["sheets"] if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]; zf = float(fl[0]["d"]) if fl else float(np.percentile(V[:, 2], 1)); PL = []
for i, s in enumerate(res["sheets"]):
    if s.get("kind") in ("wall", "horiz"): sv = np.load(os.path.join(src, f"sheet_{i:03d}.npz"))["v"]; PL.append((np.array(s["n"], float), float(s["d"]), sv.min(0) - 0.2, sv.max(0) + 0.2))
F = F[~drop]            # 남아 있는 면에서 테두리를 찾음 (아래에서 판 · 덧붙인 면 옆의 테두리는 뺌)
def tri_points(tv, tf, step=0.03):
    a_, b_, d_ = tv[tf[:, 0]], tv[tf[:, 1]], tv[tf[:, 2]]; L = np.maximum(np.linalg.norm(b_ - a_, axis=1), np.linalg.norm(d_ - a_, axis=1)); k = np.clip(np.ceil(L / step).astype(int), 1, 60); P = [a_, b_, d_]
    for kk in np.unique(k):
        if kk == 1: continue
        mm = k == kk; i, j = np.meshgrid(np.arange(kk + 1), np.arange(kk + 1)); ok = i + j <= kk; u_, w_ = (i[ok] / kk)[None, :, None], (j[ok] / kk)[None, :, None]; P.append((a_[mm][:, None] * (1 - u_ - w_) + b_[mm][:, None] * u_ + d_[mm][:, None] * w_).reshape(-1, 3))
    return np.vstack(P)
from scipy.spatial import cKDTree
NEW = cKDTree(np.vstack([tri_points(d_["v"].astype(np.float64), d_["f"]) for d_ in (np.load(p_) for p_ in sorted(glob.glob(os.path.join(src, "sheet_*.npz")) + glob.glob(os.path.join(src, "extra_*.npz"))))]))
a, b, face, comp, n_comp, bad = shf.boundary_loops(F, len(V)); fn = np.cross(v[F[:, 1]] - v[F[:, 0]], v[F[:, 2]] - v[F[:, 0]]); order = np.argsort(comp, kind="stable"); start = np.searchsorted(comp[order], np.arange(n_comp + 1))
pv, pf, pc, base, made, why = [], [], [], 0, [], dict(tangled=0, touches_removed=0, size=0, island=0, bent=0, place=0, untangled=0)
def try_fill(ring, faces):
    """ring: 테두리를 면이 도는 방향으로 따라간 정점들, faces: 그 모서리들의 면. 조건이 맞으면 막는 면을 더함."""
    global base
    if len(ring) < 3 or len(ring) > 1500: return
    P0 = v[ring]; dg = float(np.linalg.norm(P0.max(0) - P0.min(0)))
    if dg < DMIN or dg > DMAX * 1.75: why["size"] += dg >= DMIN; return
    if (NEW.query(P0, distance_upper_bound=0.04)[0] < 0.04).mean() > 0.2: why["touches_removed"] += 1; return        # 테두리의 1/5 넘게가 판 · 덧붙인 면 옆 = 판으로 바꾼 자리의 가장자리
    ring = np.asarray(ring)[::-1]; P = v[ring]; cen = P.mean(0); nf = fn[faces].sum(0); nf /= max(np.linalg.norm(nf), 1e-12); R = P - cen; A = 0.5 * np.cross(R, np.roll(R, -1, axis=0)).sum(0); area = float(np.linalg.norm(A))
    if area < 1e-6 or float(A @ nf) <= 0.2 * area: why["island"] += 1; return
    step = max(1, len(P) // 200); diam = float(np.sqrt(((P[::step, None] - P[None, ::step]) ** 2).sum(-1).max()))
    if diam < DMIN or diam > DMAX or area > AMAX: why["size"] += 1; return
    _, _, vt_ = np.linalg.svd(R, full_matrices=False); nrm = vt_[2] if vt_[2] @ A > 0 else -vt_[2]; off = float(np.abs(R @ nrm).max())
    if off > 0.35 * diam: why["bent"] += 1; return
    h = cen[2] - zf
    if h < 0.05 or h > 1.5 or any(abs(float(n_ @ cen) - d_) < 0.10 and (cen > lo_).all() and (cen < hi_).all() for n_, d_, lo_, hi_ in PL): why["place"] += 1; return
    ex = vt_[0]; ey = np.cross(nrm, ex); tris = shf._ears(np.c_[R @ ex, R @ ey]) if len(ring) <= 400 and len(set(ring.tolist())) == len(ring) else None
    if tris is None: kk = len(ring); pv.append(np.vstack([P, cen])); pf.append(np.c_[np.full(kk, kk), np.arange(kk), (np.arange(kk) + 1) % kk] + base); pc.append(np.tile(np.median(C[ring], 0), (kk + 1, 1))); base += kk + 1
    else: pv.append(P); pf.append(np.array(tris, np.int64) + base); pc.append(np.tile(np.median(C[ring], 0), (len(ring), 1))); base += len(ring)
    made.append(dict(center=np.round(cen, 3).tolist(), normal=np.round(nrm, 3).tolist(), diam_cm=round(100 * diam), area_m2=round(area, 4), height=round(float(h), 2), verts=int(len(ring)), bend=round(off / diam, 2)))
tang = []
for k in range(n_comp):
    e = order[start[k]:start[k + 1]]
    if bad[k]: tang.append(e); continue
    nxt = dict(zip(a[e].tolist(), b[e].tolist())); v0 = int(a[e].min()); ring, cur = [v0], nxt[v0]
    while cur != v0 and len(ring) <= len(e): ring.append(cur); cur = nxt[cur]
    if cur != v0 or len(ring) != len(e): why["tangled"] += 1; continue
    try_fill(ring, face[e])
# 엉킨 테두리(한 정점에서 구멍 여럿이 만나는 것 — 너덜너덜하게 찢어진 큰 구멍이 대개 이렇다): 정점을 돌아가며 같은 구멍의 다음 모서리를 찾아 고리 하나씩으로 풀어서 본다.
#  들어온 테두리 모서리 (u → v) 의 면에서 시작해 v 둘레의 면을 차례로 넘어가다가, 짝(반대 방향) 모서리가 없는 모서리를 만나면 그것이 같은 구멍의 다음 테두리 모서리.
if tang:
    te = np.concatenate(tang); bv = np.unique(np.r_[a[te], b[te]]); fm = np.flatnonzero(np.isin(F, bv).any(1)); he, hf = {}, {}
    for fi in fm:
        i_, j_, k_ = (int(x) for x in F[fi]); he[(i_, j_)] = k_; he[(j_, k_)] = i_; he[(k_, i_)] = j_; hf[(i_, j_)] = hf[(j_, k_)] = hf[(k_, i_)] = int(fi)
    seen = set()
    for e0 in te:
        u, w = int(a[e0]), int(b[e0])
        if (u, w) in seen: continue
        ring, faces, ok = [], [], True
        while (u, w) not in seen:
            seen.add((u, w)); ring.append(u); faces.append(hf[(u, w)]); x = he[(u, w)]; n_ = 0
            while (x, w) in he and n_ < 200: x = he[(x, w)]; n_ += 1
            if n_ >= 200 or (w, x) not in he: ok = False; break
            u, w = w, x
        if ok and len(ring) >= 3 and (u, w) == (int(a[e0]), int(b[e0])): n0 = len(made); try_fill(ring, np.array(faces)); why["untangled"] += len(made) > n0
        else: why["tangled"] += 1
made_s = sorted(made, key=lambda m: -m["area_m2"]); print(f"큰 구멍 {len(made)}개 · 넓이 합 {sum(m['area_m2'] for m in made):.2f} m² · 건너뜀 {why} · {time.time() - t0:.0f}초"); [print("  ", m) for m in made_s[:25]]
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if pv: np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(pv).astype(np.float32), f=np.vstack(pf).astype(np.int64), c=np.clip(np.vstack(pc), 0, 1).astype(np.float32))
res["bigholes"] = made_s; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
