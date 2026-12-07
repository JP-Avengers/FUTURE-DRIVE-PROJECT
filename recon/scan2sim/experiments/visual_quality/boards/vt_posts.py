"""곧은 세로 기둥(칠판 다리 같은 가는 쇠기둥)을 곧은 막대로 바꿈.
python vt_posts.py <작업> <vt 출력(바탕)> <새 출력> [--dry]
방법: 키프레임 깊이마다 '가는 띠'(폭 7 cm 아래 · 양옆이 10 cm 넘게 뒤)를 찾아 3D 점으로 모음 → 같은 xy 자리에 세로로 길게 쌓인 곳 = 기둥 후보
→ 후보마다 '한 번 지나간 구간'별로 직선을 맞춤(여러 번을 섞으면 뭉개짐 — one_segment/RESULT.md) → 가장 잘 본 구간의 직선 · 폭 · 색으로 막대를 만듦.
조건: 가장 잘 본 구간이 10장 · 띠 100개 넘고 곧은 선에 1.5 cm 안으로 맞고(움직이는 것 제외) · 기울기 3도 아래 · 그 자리를 본 깊이의 60 % 넘게가 '가는 띠'(판을 옆에서 본 것 제외)."""
import sys, os, json, shutil, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, glob, open3d as o3d, vtc
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DRY = "--dry" in sys.argv; t0 = time.time()
cam = vtc.cameras(job); T = cam["T"]; tt = np.asarray(cam["t"]); N = len(tt); w, h, fx, fy, cx, cy = cam["K"]; w, h = int(w), int(h)
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; ZF = float(np.median(G["FloorFill"][0][:, 2])) if "FloorFill" in G else 0.0
WMAX, BACK, CELL, ZB, HMIN, RAD, TILT, RMS, THIN, NB, FMIN, PMIN, EXT, BESIDE = 0.07, 0.10, 0.02, 0.04, 0.40, 0.08, 3.0, 0.015, 0.60, 12, 10, 100, 0.40, 0.10
HMIN, TILT = float(os.environ.get("S2S_POST_HMIN", HMIN)), float(os.environ.get("S2S_POST_TILT", TILT))      # 시험용: 짧은 기둥(의자) · 기운 다리도 받아 보기

def thin_runs(D):
    """가로줄마다 깊이가 이어지는 띠 가운데 폭이 WMAX 아래이고 양옆 4화소 안의 깊이가 모두 BACK 넘게 뒤인 것 → (줄, 첫 칸, 끝 칸, 깊이, 폭 m)"""
    ok = D > 0.2; st = np.ones((h, w), bool); st[:, 1:] = ~ok[:, 1:] | ~ok[:, :-1] | (np.abs(D[:, 1:] - D[:, :-1]) > 0.05)
    rid = np.cumsum(st.ravel()) - 1; n = np.bincount(rid); z = np.bincount(rid, D.ravel()) / n; first = np.flatnonzero(st.ravel()); j, i0 = first // w, first % w; i1 = i0 + n - 1
    pad = np.pad(np.where(ok, D, 99.0), ((0, 0), (NB, NB)), constant_values=99.0); side = []
    for sgn in (-1, 1):                       # 옆으로 NB 화소 안에서 가장 가까운 '깊이 있는 화소' 3개의 최솟값 (기둥 둘레는 깊이가 비어 있는 일이 많아 바로 옆만 보면 놓침)
        mn = np.full((h, w), 99.0); c3 = np.zeros((h, w), np.int8)
        for s in range(1, NB + 1):
            val = pad[:, NB + sgn * s:NB + sgn * s + w]; use = (val < 90) & (c3 < 3); mn = np.where(use, np.minimum(mn, val), mn); c3 += use
        side.append(mn)
    L = side[0][j, i0]; R = side[1][j, np.minimum(i1, w - 1)]
    wid = n * z / fx; val = ok.ravel()[first]; m = val & (i0 > 0) & (i1 < w - 1) & (wid < WMAX) & (L < 90) & (R < 90) & (L > z + BACK) & (R > z + BACK)
    no = val & ((wid >= WMAX) | (L <= z + BACK) | (R <= z + BACK))            # 분명히 가는 것이 아님 (넓거나, 옆이 바로 붙어 있음). 나머지 = 옆에 깊이가 없어 알 수 없음
    return (j[m], i0[m], i1[m], z[m], wid[m]), (j[no], i0[no], i1[no])

# 1) 가는 띠를 모두 모음
KK, XX, WW, CC, masks = [], [], [], [], np.zeros((N, h, w), np.uint8)        # 1 = 가는 띠 · 2 = 분명히 아님 · 0 = 알 수 없음
for k in range(N):
    D = vtc.read_depth(cam["depth"][k]); (j, i0, i1, z, wid), no = thin_runs(D)
    for a, b, c in zip(*no): masks[k, a, b:c + 1] = 2
    if not len(j): continue
    u = (i0 + i1) / 2; ray = np.stack([(u - cx) / fx, (j - cy) / fy, np.ones(len(j))], 1); dirw = ray @ T[k][:3, :3].T
    X = dirw * z[:, None] + T[k][:3, 3]; dxy = dirw[:, :2] / (np.linalg.norm(dirw[:, :2], axis=1, keepdims=True) + 1e-9); X[:, :2] += dxy * np.minimum(wid, 0.06)[:, None] / 2      # 보이는 겉면 → 기둥 가운데
    col = cv2.imread(cam["color"][k])[:, :, ::-1]; KK.append(np.full(len(j), k)); XX.append(X); WW.append(np.maximum(wid - z / fx, 0.01));        # 띠 가장자리 화소는 반쯤만 걸친 것 → 폭에서 한 화소를 뺌
    CC.append(col[j, np.round(u).astype(int)])
    for a, b, c in zip(j, i0, i1): masks[k, a, max(0, b - 1):c + 2] = 1
KK, XX, WW, CC = np.concatenate(KK), np.vstack(XX), np.concatenate(WW), np.vstack(CC).astype(np.float32); print(f"가는 띠 {len(KK)} · {time.time() - t0:.0f}초", flush=True)

# 2) 같은 xy 에 세로로 길게 쌓인 곳
keep = (XX[:, 2] > ZF + 0.02) & (XX[:, 2] < ZF + 2.4); KK, XX, WW, CC = KK[keep], XX[keep], WW[keep], CC[keep]
o = XX[:, :2].min(0); ij = np.floor((XX[:, :2] - o) / CELL).astype(int); iz = np.floor((XX[:, 2] - ZF) / ZB).astype(int); nx, ny = ij.max(0) + 1; nz = iz.max() + 1
occ = np.zeros((nx, ny, nz), bool); occ[ij[:, 0], ij[:, 1], iz] = True; occ = ndi.binary_closing(ndi.maximum_filter(occ, size=(3, 3, 1)), structure=np.ones((1, 1, 3), bool))
run = np.zeros((nx, ny), np.int32); best = run.copy()
for z_ in range(nz): run = (run + 1) * occ[:, :, z_]; best = np.maximum(best, run)
cnt = np.zeros((nx, ny), np.int32); np.add.at(cnt, (ij[:, 0], ij[:, 1]), 1); cnt = ndi.uniform_filter(cnt.astype(np.float32), 3)
ci, cj = np.nonzero(best * ZB >= HMIN); order = np.argsort(-(best[ci, cj] * 1000 + cnt[ci, cj])); cands = []
for q in order:
    c = o + (np.array([ci[q], cj[q]]) + .5) * CELL
    if all(np.linalg.norm(c - c2) > 0.12 for c2 in cands): cands.append(c)
print("후보", len(cands), flush=True); tree = cKDTree(XX[:, :2])

def fit(Z, P):
    """x(z) · y(z) 직선 (2.5 cm 밖은 한 번 버리고 다시) → (기울기 2, 절편 2, 안쪽 표시, rms)"""
    m = np.ones(len(Z), bool)
    for _ in range(2):
        if m.sum() < 8: return None
        A = np.c_[Z[m], np.ones(m.sum())]; co = np.linalg.lstsq(A, P[m], rcond=None)[0]; res = np.linalg.norm(P - (np.c_[Z, np.ones(len(Z))] @ co), axis=1); m = res < 0.025
    if m.sum() < 8: return None
    return co[0], co[1], m, float(np.sqrt((res[m] ** 2).mean()))

posts, skipped = [], []
for c in cands:
    idx = np.array(tree.query_ball_point(c, RAD)); c = np.median(XX[idx, :2], 0); idx = np.array(tree.query_ball_point(c, RAD)); ks = np.unique(KK[idx]); cuts = [0]
    for a in range(1, len(ks)):
        if tt[ks[a]] - tt[ks[a - 1]] > 5.0 or tt[ks[a]] - tt[ks[cuts[-1]]] > 30.0: cuts.append(a)
    cuts.append(len(ks)); ps = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        if b - a < 4: continue
        m = np.isin(KK[idx], ks[a:b]); I = idx[m]; r = fit(XX[I, 2], XX[I, :2])
        if r is None: continue
        sl, ic, inl, rms = r; I = I[inl]; z0, z1 = np.percentile(XX[I, 2], [1, 99])
        if rms > RMS or z1 - z0 < min(0.30, HMIN): continue
        ps.append(dict(n=int(inl.sum()), frames=int(b - a), t=float(tt[ks[a]]), sl=sl, ic=ic, rms=rms, z0=float(z0), z1=float(z1), tilt=float(np.degrees(np.arctan(np.hypot(*sl)))), I=I))
    info = dict(xy=np.round(c, 3).tolist(), passes=len(ps))
    if not ps: info["why"] = "곧은 선으로 맞는 구간이 없음"; skipped.append(info); continue
    b = max(ps, key=lambda p: p["n"]); info.update(best_frames=b["frames"], best_points=b["n"], tilt_deg=round(b["tilt"], 2), rms_cm=round(b["rms"] * 100, 2))
    if b["frames"] < FMIN or b["n"] < PMIN: info["why"] = "가장 잘 본 구간도 짧음"; skipped.append(info); continue
    z0, z1 = min(p["z0"] for p in ps), max(p["z1"] for p in ps); zm = (z0 + z1) / 2; cs = np.array([p["sl"] * zm + p["ic"] for p in ps]); wts = np.array([p["n"] for p in ps], float)
    xy = np.array([cs[np.argsort(cs[:, a])][np.searchsorted(np.cumsum(wts[np.argsort(cs[:, a])]), wts.sum() / 2)][a] for a in (0, 1)])       # 무게 붙은 가운데값
    info.update(xy=np.round(xy, 3).tolist(), z0=round(z0, 3), z1=round(z1, 3), spread_cm=round(float(np.linalg.norm(cs - xy, axis=1).max()) * 100, 1), width_cm=round(float(np.median(WW[b["I"]])) * 100, 1))
    if b["tilt"] > TILT: info["why"] = "기울어 있음"; skipped.append(info); continue
    if z1 - z0 < HMIN: info["why"] = "짧음"; skipped.append(info); continue
    info["_I"] = b["I"]; posts.append(info)

# 3) 높이 5 cm 마다 그 자리가 어떻게 보였나: 가는 띠 / 다른 면에 붙어 있음(보이지만 가늘지 않음) / 비어 있음(뒤가 보임) / 모름
#    기둥 = '가는 띠' 비율이 THIN 넘는 가장 긴 이어진 토막. 위 · 아래로는 '모름'을 지나 '붙어 있음'(칠판 · 바닥)을 만나면 거기까지 잇고, '비어 있음'을 만나면 잇지 않음.
samples = [np.c_[np.tile(p["xy"], (len(zs), 1)), zs] for p in posts for zs in [np.arange(ZF + 0.025, ZF + 2.4, 0.05)]]
obs = [np.zeros(len(S)) for S in samples]; thin = [np.zeros(len(S)) for S in samples]; thru = [np.zeros(len(S)) for S in samples]
for k in range(0, N, 2):
    Ti = np.linalg.inv(T[k]); D = None
    for q, S in enumerate(samples):
        if np.linalg.norm(T[k][:2, 3] - posts[q]["xy"]) > 4.0: continue
        Xc = S @ Ti[:3, :3].T + Ti[:3, 3]; m = Xc[:, 2] > 0.25
        if not m.any(): continue
        uu = np.round(Xc[m, 0] / Xc[m, 2] * fx + cx).astype(int); vv = np.round(Xc[m, 1] / Xc[m, 2] * fy + cy).astype(int); inb = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
        if not inb.any(): continue
        if D is None: D = vtc.read_depth(cam["depth"][k])
        dv = D[vv[inb], uu[inb]]; dz = dv - Xc[m, 2][inb]; see = (dv > 0.2) & (dz > -0.05) & (dz < 0.02)       # 기둥 겉면은 가운데보다 앞 — 2 cm 넘게 뒤면 뒤의 벽을 본 것
        ii = np.flatnonzero(m)[inb]; mk = masks[k][vv[inb], uu[inb]]; obs[q][ii] += see & (mk > 0); thin[q][ii] += see & (mk == 1); thru[q][ii] += (dv > 0.2) & (dz > 0.10)
standing = o3d.t.geometry.RaycastingScene(); lying = o3d.t.geometry.RaycastingScene(); nst = nly = 0           # 서 있는 판(칠판 · 문 · 벽): 기둥이 그 옆을 따라 올라가는지 보는 데 씀
for f_ in sorted(glob.glob(os.path.join(src, "sheet_*.npz"))):
    sh = np.load(f_); tri = sh["v"][sh["f"]].astype(np.float64); nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); nrm = nrm[np.linalg.norm(nrm, axis=1) > 1e-12]
    if not len(nrm): continue
    if np.abs(nrm[:, 2] / np.linalg.norm(nrm, axis=1)).mean() < 0.5: standing.add_triangles(o3d.core.Tensor(sh["v"].astype(np.float32)), o3d.core.Tensor(sh["f"].astype(np.uint32))); nst += 1
    else: lying.add_triangles(o3d.core.Tensor(sh["v"].astype(np.float32)), o3d.core.Tensor(sh["f"].astype(np.uint32))); nly += 1
keepers = []
for q, p in enumerate(posts):
    zs = samples[q][:, 2]; cp = standing.compute_closest_points(o3d.core.Tensor(samples[q].astype(np.float32)))["points"].numpy() if nst else samples[q] + 9
    beside = (np.linalg.norm(cp - samples[q], axis=1) < BESIDE) & (np.abs(cp[:, 2] - zs) < 0.02)          # 같은 높이에서 판이 옆에 있음 (판 위 · 아래 끝을 넘어가면 아님)
    under = lying.compute_distance(o3d.core.Tensor(samples[q].astype(np.float32))).numpy() < 0.03 if nly else np.zeros(len(zs), bool); fr_ = thin[q] / np.maximum(obs[q], 1); empty = (thru[q] >= 4) & (thru[q] > 2 * obs[q]); known = (obs[q] >= 4) & ~empty; good = known & (fr_ >= THIN)
    good = ndi.binary_closing(np.r_[False, good, False], np.ones(3, bool))[1:-1]; lab, nl = ndi.label(good)
    p["seen"] = int(obs[q].sum()); p["by_height"] = "".join("." if e_ else "-" if not k_ else str(min(9, int(f_ * 10))) for e_, k_, f_ in zip(empty, known, fr_))      # 바닥부터 5 cm 씩: 숫자 = 가는 띠 비율(0~9) · '-' 모름 · '.' 비어 있음
    if nl == 0: p["why"] = "가는 띠로 본 비율이 낮음"; skipped.append({k_: v_ for k_, v_ in p.items() if k_ != "_I"}); continue
    sz = ndi.sum(good, lab, range(1, nl + 1)); g = np.flatnonzero(lab == 1 + int(np.argmax(sz))); a, b = int(g[0]), int(g[-1]); p["thin_frac"] = round(float(thin[q][g].sum() / max(obs[q][g].sum(), 1)), 2)
    p["thin_z0"], p["thin_z1"] = round(float(zs[a]), 3), round(float(zs[b]), 3); attached = known & ~good; lo, hi = a, b
    ref = b; touch = None
    for i in range(b + 1, len(zs)):                 # 위로: 비어 있거나 누운 판(책상 윗면)을 만나면 끝. 서 있는 판 옆이면 판을 따라 계속. 그 사이 EXT 까지는 건너뜀
        if empty[i] or under[i] or zs[i] - zs[ref] > EXT + 0.01: break
        if beside[i]: ref = hi = i
        elif attached[i] and touch is None: touch = i
    if hi == b and touch is not None: hi = touch       # 옆에 판이 없으면 처음 닿는 데까지만
    i = a - 1
    while i >= 0 and not known[i] and not empty[i]: i -= 1
    if i < 0 or attached[i]: lo = max(i, 0)                                              # 아래: 바닥 또는 받침까지
    p["z0"] = round(float(ZF if lo == 0 else zs[lo]), 3); p["z1"] = round(float(zs[hi] + 0.025), 3)
    if zs[b] - zs[a] < HMIN: p["why"] = "가는 부분이 짧음"; skipped.append({k_: v_ for k_, v_ in p.items() if k_ != "_I"})
    else: keepers.append(p)
print(f"막대로 바꿀 기둥 {len(keepers)} · 버린 후보 {len(skipped)} · {time.time() - t0:.0f}초", flush=True)
for p in keepers: print("  기둥", {k_: v_ for k_, v_ in p.items() if k_ != "_I"})
for p in skipped: print("  버림", p)
if DRY: sys.exit()

# 4) 막대(팔각 기둥) · 색(가장 잘 본 구간의 높이별 가운데값) · 뭉개진 원래 면 지우기
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); drop = np.load(os.path.join(out, "visual_drop.npy")); cen = V[F].mean(1); NS, TH = 8, 64
tex = np.zeros((TH, 8 * len(keepers), 3), np.uint8); vs, fs, uvs = [], [], []; base = 0
for q, p in enumerate(keepers):
    I = p.pop("_I"); r = float(np.clip(p["width_cm"] / 200, 0.01, 0.03)); z0, z1 = p["z0"], p["z1"]; p["radius_cm"] = round(r * 100, 1)
    med = np.median(CC[I], 0); zb = np.clip(((z1 - XX[I, 2]) / (z1 - z0) * TH).astype(int), 0, TH - 1); colz = np.tile(med, (TH, 1))
    for a in range(0, TH, 4):
        m = (zb >= a) & (zb < a + 4)
        if m.sum() >= 5: colz[a:a + 4] = np.median(CC[I][m], 0)
    colz = ndi.uniform_filter1d(colz, 9, axis=0, mode="nearest"); tex[:, 8 * q:8 * q + 8] = colz[:, None]; p["color"] = np.round(med).astype(int).tolist()
    ang = np.arange(NS) * 2 * np.pi / NS + np.pi / NS; ring = np.c_[np.cos(ang), np.sin(ang)] * r / np.cos(np.pi / NS) + p["xy"]
    v = np.vstack([np.c_[ring, np.full(NS, z0)], np.c_[ring, np.full(NS, z1)], [[p["xy"][0], p["xy"][1], z1]]]); f = []
    for a in range(NS): b_ = (a + 1) % NS; f += [[a, b_, NS + b_], [a, NS + b_, NS + a], [NS + a, NS + b_, 2 * NS]]
    uq = (8 * q + 4) / tex.shape[1]; uv = np.r_[np.c_[np.full(NS, uq), np.zeros(NS)], np.c_[np.full(NS, uq), np.ones(NS)], [[uq, 1.0]]]
    vs.append(v); fs.append(np.array(f) + base); uvs.append(uv); base += len(v)
    kill = (np.linalg.norm(cen[:, :2] - p["xy"], axis=1) < r + 0.04) & (cen[:, 2] > max(p["thin_z0"] - 0.03, ZF + 0.08)) & (cen[:, 2] < z1 + 0.01)       # 바닥 가까이는 지우지 않음 (바닥 판의 구멍을 메우는 면이 있음)
    kill &= ~drop; drop |= kill; p["faces_removed"] = int(kill.sum())
if keepers:
    n = len(res["sheets"]); cv2.imwrite(os.path.join(out, f"sheet_{n:03d}.jpg"), tex[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95]); np.savez(os.path.join(out, f"sheet_{n:03d}.npz"), v=np.vstack(vs).astype(np.float32), f=np.vstack(fs), uv=np.vstack(uvs).astype(np.float32))
    res["sheets"].append(dict(kind="posts", count=len(keepers)))
res["posts"] = keepers; res["posts_skipped"] = skipped; res["posts_s"] = round(time.time() - t0, 1); np.save(os.path.join(out, "visual_drop.npy"), drop)
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); print(f"끝 {time.time() - t0:.0f}초")
