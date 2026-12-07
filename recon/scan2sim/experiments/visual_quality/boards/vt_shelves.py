"""책장을 곧은 판(세로판 · 선반) + 사진 텍스쳐로 바꿈.
python vt_shelves.py <작업> <vt 출력(바탕)> <새 출력> [--dry] [--pic=정면도.png] [--people=0-150,1440-1460,...]
찾는 법: 벽 판마다, 그 벽 앞 60 cm 안의 깊이 원본 점(법선 붙음)을 벽을 마주 본 정면도(가로 = 벽 따라, 세로 = 높이, 1 cm 칸)에 쌓음
 → 옆을 보는 점이 세로로 길게 선 곳 = 세로판 · 이웃한 세로판 사이에서 위 · 아래를 보는 점이 폭의 60 % 넘게 가로로 이어진 높이 = 선반
 → 선반이 둘 넘는 칸만 책장. 앞 테두리의 자리(책장 깊이)는 벽을 등진 점이 벽에서 몇 cm 에 모이는지로 잡음.
 (메쉬가 아니라 깊이 원본에서 찾는 까닭: 2 cm 두께 판은 메쉬에서 뭉개지지만 원본 정면도에서는 1 ~ 2 cm 선으로 또렷함)
만드는 것: 판마다 얇은 상자 + 선반과 선반 사이마다 뒷판 네모(칸 안을 빈틈없이 닫음). 넓은 면(세로판 양옆 · 선반 위아래)은 사진(facebake.py)이고 밝기는 스캔 색에 맞춤. 사진이 없는 면 · 앞 테두리는 가까운 스캔 색을 그대로 입힘(모양만 곧게). 뒷판은 원래 벽 판 그대로.
지키는 것: 바꾼 뒤 책장 둘레의 깊이 점이 면에서 크게 멀어지면(평균 거리 1.25배 넘음) 그 책장은 되돌림. 원래 면은 판에서 4 cm 안이면 지우되, 물건에 붙은 면은 판과 나란한 것만 지움(물건 옆면은 판에 닿게 둠. 4 cm 보다 낮은 물건은 사라짐)."""
import sys, os, json, math, shutil, time, glob
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, open3d as o3d, vtc, vt, facebake
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DRY = "--dry" in sys.argv; t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); ZF = float(np.median(G["FloorFill"][0][:, 2])) if "FloorFill" in G else 0.0
res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); cam0 = vtc.cameras(job); N = len(cam0["T"]); KI = np.arange(N); people = np.zeros(N, bool)
for r_ in opt("people", "").split(","):          # 사람이 찍힌 구간 (기본값은 연구실 촬영)
    if not r_: continue
    a_, b_ = r_.split("-"); people |= (KI >= int(a_)) & (KI <= int(b_))
fl = [s_ for s_ in res["sheets"] if s_.get("kind") == "horiz" and abs(s_["n"][2]) > 0.9 and abs(s_["d"]) < 0.3]; ZFL = float(max(fl, key=lambda s_: s_.get("area", 0))["d"]) * float(np.sign(max(fl, key=lambda s_: s_.get("area", 0))["n"][2])) if fl else ZF       # 진짜 바닥 높이 (바닥 판). ZF 는 바닥 메움 면이라 몇 cm 낮을 수 있음
B = facebake.Baker(job, people); T = B.T; w, h, fx, fy, cx, cy = B.w, B.h, B.fx, B.fy, B.cx, B.cy; uu, vv = np.meshgrid(np.arange(w), np.arange(h))
RES, DEPTH, ZMAX, TDEF, COVER, EXP, GUARD, NSL, RIM = 0.01, 0.60, 2.4, 0.018, 0.60, 0.04, 1.25, 6, 0.02      # 정면도 칸 · 벽 앞 범위 · 높이 · 판 두께(못 재면) · 선반이 칸을 덮는 비율 · 지우는 여유 · 깊이 지킴

def frame_points(k):
    """키프레임 깊이 → 씬 좌표 점 · 법선 (이웃 화소 차로, 카메라 쪽을 보게)"""
    D = B.depth(k); X = np.stack([(uu - cx) / fx * D, (vv - cy) / fy * D, D], -1); ok = D > 0.2; dx = X[1:-1, 2:] - X[1:-1, :-2]; dy = X[2:, 1:-1] - X[:-2, 1:-1]; nn = np.cross(dx, dy); ln = np.linalg.norm(nn, axis=-1)
    good = ok[1:-1, 1:-1] & ok[1:-1, 2:] & ok[1:-1, :-2] & ok[2:, 1:-1] & ok[:-2, 1:-1] & (ln > 1e-9) & (np.abs(dx[..., 2]) < 0.03) & (np.abs(dy[..., 2]) < 0.03)
    P = X[1:-1, 1:-1][good]; nn = nn[good] / ln[good][:, None]; nn[(nn * P).sum(1) > 0] *= -1; R = T[k][:3, :3]; return P @ R.T + T[k][:3, 3], nn @ R.T

# 1) 벽 판마다 정면도에 깊이 원본을 쌓음
walls = []
for i, s in enumerate(res["sheets"]):
    if s.get("kind") != "wall" or s.get("area", 0) < 2: continue
    nw = np.array(s["n"], float); dw = float(s["d"]); sh = np.load(os.path.join(src, f"sheet_{i:03d}.npz")); ea = np.cross([0, 0, 1.0], nw); ea /= np.linalg.norm(ea); a = sh["v"] @ ea
    if any(abs(nw @ w_["n"]) > 0.99 and nw @ w_["n"] > 0 and abs(dw - w_["d"]) < 0.03 for w_ in walls):
        w_ = next(w_ for w_ in walls if nw @ w_["n"] > 0.99 and abs(dw - w_["d"]) < 0.03); w_["A0"], w_["A1"] = min(w_["A0"], a.min()), max(w_["A1"], a.max()); continue
    walls.append(dict(sheet=i, n=nw, d=dw, ea=ea, A0=float(a.min()), A1=float(a.max())))
Hh = int(ZMAX / RES)
for w_ in walls: w_["A0"] -= 0.3; w_["A1"] += 0.3; w_["W"] = int((w_["A1"] - w_["A0"]) / RES) + 1; w_["img"] = np.zeros((NSL, 4, Hh, w_["W"]), np.float32); w_["bh"] = np.zeros(80); w_["mid"] = w_["n"] * w_["d"] + w_["ea"] * (w_["A0"] + w_["A1"]) / 2
for k in range(0, N, 2):
    if people[k]: continue
    near = [w_ for w_ in walls if T[k][:3, 2] @ w_["n"] < -0.15 and 0 < T[k][:3, 3] @ w_["n"] - w_["d"] < 4.5]
    if not near: continue
    P, nn = frame_points(k)
    for w_ in near:
        b = P @ w_["n"] - w_["d"]; a = P @ w_["ea"]; m = (b > -0.05) & (b < DEPTH) & (a > w_["A0"]) & (a < w_["A1"]) & (P[:, 2] > ZF + 0.02) & (P[:, 2] < ZF + ZMAX - 0.01)
        if m.sum() < 200: continue
        ia = ((a[m] - w_["A0"]) / RES).astype(int); iz = ((P[m, 2] - ZF) / RES).astype(int); nm = nn[m]; sf = nm @ w_["n"]; ib = np.clip((b[m] / DEPTH * NSL).astype(int), 0, NSL - 1)       # 벽에서의 거리로 여섯 겹 — 책장 깊이를 안 뒤에 그 안쪽 겹만 씀 (책장 앞 바닥 · 물건 제외)
        for j, mm in enumerate((nm[:, 2] > 0.85, nm[:, 2] < -0.85, nm @ w_["ea"] > 0.85, nm @ w_["ea"] < -0.85)): np.add.at(w_["img"][:, j], (ib[mm], iz[mm], ia[mm]), 1)
        w_["bh"] += np.histogram(b[m][sf > 0.85], bins=np.linspace(-0.1, 0.7, 81))[0]
print(f"벽 {len(walls)} · 정면도 쌓음 {time.time() - t0:.0f}초", flush=True)

# 2) 정면도에서 세로판 · 선반 찾기
def runs(mask, gap):
    """참인 줄 번호들을 gap 까지 건너뛰며 이어 붙인 토막들 [(처음, 끝)]"""
    idx = np.flatnonzero(mask); out_ = []
    for i in idx:
        if out_ and i - out_[-1][1] <= gap + 1: out_[-1][1] = i
        else: out_.append([i, i])
    return out_
thr = lambda im: max(3.0, 0.05 * float(np.percentile(im[im > 0], 95))) if (im > 0).any() else 1e9
units = []
for w_ in walls:
    bh = w_["bh"]; back = bh[5:15].sum(); j = 25 + int(np.argmax(bh[25:70])); front = bh[j - 1:j + 2].sum(); w_["front"] = [round(-0.1 + (j + .5) * 0.01, 3), int(front), int(back)]
    if front < 3000 or front < 0.03 * back: continue
    Bf = -0.1 + (j + .5) * 0.01; up, dn, sp, sm = w_["ev"] = w_["img"][:max(1, int(round((Bf + 0.02) / DEPTH * NSL)))].sum(0); sd = sp + sm; S = sd > thr(sd); S3 = S | np.roll(S, 1, 1) | np.roll(S, -1, 1); cov = S3.sum(0) * RES; ups = []
    for a_i in np.argsort(-cov):
        if cov[a_i] < 0.6: break
        if any(abs(a_i - u_["i"]) < 8 for u_ in ups): continue
        rr = max(runs(S3[:, a_i], 10), key=lambda r: r[1] - r[0]); lo, hi = max(a_i - 3, 0), min(a_i + 4, w_["W"]); ws = sd[rr[0]:rr[1] + 1, lo:hi].sum(0)
        if (rr[1] - rr[0]) * RES < 0.6 or S3[rr[0]:rr[1] + 1, a_i].mean() < 0.75: continue          # 짧거나, 곧게 서 있지 않음(기운 것은 한 줄을 다 채우지 못함)
        lo2, hi2 = max(a_i - 7, 0), min(a_i + 8, w_["W"]); wp, wm = sp[rr[0]:rr[1] + 1, lo2:hi2].sum(0), sm[rr[0]:rr[1] + 1, lo2:hi2].sum(0); xs = w_["A0"] + (np.arange(lo2, hi2) + .5) * RES
        ac = w_["A0"] + (float((np.arange(lo, hi) * ws).sum() / max(ws.sum(), 1e-9)) + .5) * RES; a1 = float((xs * wp).sum() / max(wp.sum(), 1e-9)); a0 = float((xs * wm).sum() / max(wm.sum(), 1e-9)); both = min(wp.sum(), wm.sum()) > 0.1 * max(wp.sum(), wm.sum()) and 0.008 <= a1 - a0 <= 0.09
        ups.append(dict(i=int(a_i), a=ac, a0=a0 if both else None, a1=a1 if both else None, z0=ZF + rr[0] * RES, z1=ZF + (rr[1] + 1) * RES))      # a0 · a1 = 판의 왼쪽 · 오른쪽 면 자리 (책장 통이 맞닿은 곳은 옆판이 두 장이라 두꺼움)
    ups.sort(key=lambda u_: u_["a"]); E = (up > thr(up)) | (dn > thr(dn)); E3 = E | np.roll(E, 1, 0) | np.roll(E, -1, 0); bays = []
    for L, R_ in zip(ups[:-1], ups[1:]):
        if not (0.3 <= R_["a"] - L["a"] <= 1.3) or min(L["z1"], R_["z1"]) - max(L["z0"], R_["z0"]) < 0.5: continue
        cols = slice(L["i"] + 3, R_["i"] - 2); rowcov = E3[:, cols].mean(1); shelves = []
        for r0, r1 in runs(rowcov >= COVER, 1):
            if ZF + (r0 + r1 + 1) / 2 * RES < ZFL + 0.06 or r0 * RES > max(L["z1"], R_["z1"]) - ZF + 0.05: continue       # 바닥(책장 밑으로 보이는 바닥)은 선반이 아님
            sl = slice(max(r0 - 1, 0), r1 + 2); zz = ZF + (np.arange(sl.start, sl.stop) + .5) * RES; su, sdn = up[sl, cols].sum(1), dn[sl, cols].sum(1); has_u, has_d = su.sum() > 0.3 * (su.sum() + sdn.sum()), sdn.sum() > 0.3 * (su.sum() + sdn.sum())
            zu = float((zz * su).sum() / max(su.sum(), 1e-9)); zd = float((zz * sdn).sum() / max(sdn.sum(), 1e-9)); shelves.append(dict(zu=zu if has_u else None, zd=zd if has_d else None))
        if len(shelves) >= 2: bays.append(dict(L=L, R=R_, shelves=shelves))
    if not bays: continue
    tm = [s_["zu"] - s_["zd"] for b_ in bays for s_ in b_["shelves"] if s_["zu"] and s_["zd"] and 0.008 <= s_["zu"] - s_["zd"] <= 0.04]; t = float(np.clip(np.median(tm), 0.012, 0.03)) if len(tm) >= 3 else TDEF
    for u_ in ups:
        if u_["a0"] is None: u_["a0"], u_["a1"] = u_["a"] - t / 2, u_["a"] + t / 2
    for b_ in bays:
        for s_ in b_["shelves"]: s_["z"] = (s_["zu"] + s_["zd"]) / 2 if s_["zu"] and s_["zd"] and 0.008 <= s_["zu"] - s_["zd"] <= 0.04 else (s_["zu"] - t / 2 if s_["zu"] else s_["zd"] + t / 2)
    used_up = {id(u_): u_ for b_ in bays for u_ in (b_["L"], b_["R"])}
    for u_ in used_up.values():                                   # 세로판은 닿는 선반의 맨 위 · 맨 아래까지 (바닥 가까우면 바닥까지)
        zs = [s_["z"] for b_ in bays if u_ is b_["L"] or u_ is b_["R"] for s_ in b_["shelves"]]; u_["z1"] = max(u_["z1"], max(zs) + t / 2) if max(zs) + t / 2 - u_["z1"] < 0.08 else u_["z1"]; u_["z0"] = ZF if min(u_["z0"], min(zs) - t / 2) - ZFL < 0.15 else min(u_["z0"], min(zs) - t / 2)
    units.append(dict(wall=w_, Bf=Bf, t=t, ups=list(used_up.values()), bays=bays))
    print(f"책장: 벽 판 {w_['sheet']} · 깊이 {Bf * 100:.0f} cm · 판 두께 {t * 100:.1f} cm · 세로판 {len(used_up)} (두께 cm {[round((u_['a1'] - u_['a0']) * 100, 1) for u_ in sorted(used_up.values(), key=lambda u_: u_['a'])]}) · 칸 {len(bays)} · 선반 {sum(len(b_['shelves']) for b_ in bays)}", flush=True)
    for b_ in bays: print(f"   칸 폭 {b_['R']['a'] - b_['L']['a']:.2f} m · 선반 높이(cm)", [round((s_["z"] - ZFL) * 100) for s_ in b_["shelves"]])
if opt("pic", ""):
    tiles = []
    for u in units:
        w_ = u["wall"]; im = np.stack([(w_["ev"][2] + w_["ev"][3]) / thr(w_["ev"][2] + w_["ev"][3]), w_["ev"][0] / thr(w_["ev"][0]), w_["ev"][1] / thr(w_["ev"][1])], -1); v8 = (np.clip(im / 4, 0, 1) * 255).astype(np.uint8)[::-1].copy(); row = lambda z: Hh - 1 - int((z - ZF) / RES)
        for p_ in u["ups"]: cv2.line(v8, (int((p_["a"] - w_["A0"]) / RES), row(p_["z0"])), (int((p_["a"] - w_["A0"]) / RES), row(p_["z1"])), (255, 255, 255), 1)
        for b_ in u["bays"]:
            for s_ in b_["shelves"]: cv2.line(v8, (int((b_["L"]["a"] - w_["A0"]) / RES), row(s_["z"])), (int((b_["R"]["a"] - w_["A0"]) / RES), row(s_["z"])), (255, 255, 0), 1)
        tiles.append(v8)
    if tiles: Wm = max(t_.shape[1] for t_ in tiles); cv2.imwrite(opt("pic", ""), np.vstack([np.pad(t_, ((0, 0), (0, Wm - t_.shape[1]), (0, 0))) for t_ in tiles])[:, :, ::-1])
print(f"책장 {len(units)} · {time.time() - t0:.0f}초", flush=True)
if DRY: sys.exit()
if not units:                                                     # 하나도 없어도 출력은 만든다 (다음 단계가 이 폴더에서 이어 감 — run_all.py)
    if os.path.isdir(out): shutil.rmtree(out)
    shutil.copytree(src, out); res["shelves"] = []; res["shelves_s"] = round(time.time() - t0, 1); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float); sys.exit()

# 3) 판 → 면. 벽 좌표 (a 벽 따라, b 벽에서 앞으로, z)
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); nsheet = len(res["sheets"]); done, undone = [], []; zc = np.array([0, 0, 1.0])
sheets0 = [(s_["v"], s_["f"]) for s_ in (np.load(f_) for f_ in sorted(glob.glob(os.path.join(src, "sheet_*.npz"))))]
def rc_scene(parts):
    sc = o3d.t.geometry.RaycastingScene()
    for v_, f_ in parts:
        if len(f_): sc.add_triangles(o3d.core.Tensor(np.asarray(v_, np.float32)), o3d.core.Tensor(np.asarray(f_, np.uint32)))
    return sc
for u in units:
    w_ = u["wall"]; nw, dw, ea, Bf, t = w_["n"], w_["d"], w_["ea"], u["Bf"], u["t"]; pt = lambda a, b, z: ea * a + nw * (b + dw) + zc * z; B0, BP = 0.005, 0.012; faces, boxes, cells = [], [], []
    for p_ in u["ups"]:
        a0, a1, z0, z1 = p_["a0"], p_["a1"], p_["z0"], p_["z1"]; boxes.append((a0, a1, z0, z1))
        faces += [dict(O=pt(a0, B0, z1), U=nw, W=-zc, wu=Bf - B0, hv=z1 - z0, N=-ea), dict(O=pt(a1, Bf, z1), U=-nw, W=-zc, wu=Bf - B0, hv=z1 - z0, N=ea),
                  dict(O=pt(a0, Bf, z1), U=ea, W=-zc, wu=a1 - a0, hv=z1 - z0, N=nw, solid=True), dict(O=pt(a0, B0, z1), U=ea, W=nw, wu=a1 - a0, hv=Bf - B0, N=zc, solid=True)]
    for b_ in u["bays"]:
        aL, aR = b_["L"]["a1"], b_["R"]["a0"]
        for s_ in b_["shelves"]:
            z = s_["z"]; boxes.append((aL, aR, z - t / 2, z + t / 2))
            faces += [dict(O=pt(aL, B0, z + t / 2), U=ea, W=nw, wu=aR - aL, hv=Bf - B0, N=zc), dict(O=pt(aL, B0, z - t / 2), U=ea, W=nw, wu=aR - aL, hv=Bf - B0, N=-zc), dict(O=pt(aL, Bf, z + t / 2), U=ea, W=-zc, wu=aR - aL, hv=t, N=nw, solid=True)]
        zs_ = sorted(s_["z"] for s_ in b_["shelves"])
        for zlo, zhi in zip(zs_[:-1], zs_[1:]):                     # 선반과 선반 사이마다 뒷판도 곧은 네모로 (칸 안을 빈틈없이 닫음 — 틈으로 흰 바탕이 비치거나 원래 면의 톱니가 보이지 않게)
            if zhi - zlo > t + 0.03: faces.append(dict(O=pt(aL, BP, zhi - t / 2), U=ea, W=-zc, wu=aR - aL, hv=zhi - zlo - t, N=nw, back=True)); cells.append((aL, aR, zlo + t / 2, zhi - t / 2))
    photo = [f for f in faces if not f.get("solid")]
    for f in photo: B.plan(f, nviews=2)
    B.load([k for f in photo for k in f["views"]])
    for f in photo: B.bake(f)
    # 색의 기준은 스캔: 사진이 없는 면 · 앞 테두리는 가까운 스캔 정점의 색을 그대로 입히고, 사진 면은 밝기를 그 면의 스캔 색에 맞춤 (판마다 색이 따로 놀지 않게)
    va, vb = V @ ea, V @ nw - dw; vsel = (vb > -0.05) & (vb < Bf + 0.06) & (va > min(p_["a"] for p_ in u["ups"]) - 0.1) & (va < max(p_["a"] for p_ in u["ups"]) + 0.1); tree = cKDTree(V[vsel]); vcol = C[vsel].astype(np.float32) * 255; med = np.median(vcol, 0)
    for f in faces:
        mt = facebake.mesh_tex(f, tree, vcol, med)
        if not f.get("solid") and f["got"].any():
            tx = f["tex"].astype(np.float32) * np.clip(np.median(mt.reshape(-1, 3), 0) / np.maximum(np.median(f["tex"][f["got"]], 0), 1.0), 0.75, 1.3); th_, tw_ = tx.shape[:2]
            # 면의 가장자리 RIM 안은 스캔 색으로 서서히 바꿈: 사진이 조금만 어긋나도 옆 면(밝은 벽 · 뒷판)의 색이 가장자리에 묻어 흰 줄 · 점으로 튐
            yy, xx = np.mgrid[0:th_, 0:tw_]; rim = np.minimum(np.minimum(xx + .5, tw_ - xx - .5) * f["wu"] / tw_, np.minimum(yy + .5, th_ - yy - .5) * f["hv"] / th_); wgt = np.clip(rim / RIM, 0, 1)[..., None]
            f["tex"] = np.clip(tx * wgt + cv2.resize(mt, (tw_, th_), interpolation=cv2.INTER_LINEAR).astype(np.float32) * (1 - wgt), 0, 255).astype(np.uint8)
    bv, bf, buv, img = facebake.atlas_mesh(faces, med); views = sorted({k for f in photo for k in f["used"]})
    # 지울 면. 판 · 뒷판에서 EXP 안의 면을 둘로 나눔:
    #  · 물건에 붙지 않은 것(5 cm 안에 '판에서 먼 면'의 큰 덩어리가 없음) = 판의 뭉개진 껍질 → 모두 지움 (빈 선반 둘레가 깨끗해짐)
    #  · 물건에 붙은 것 → 판과 나란한 면(물건 둘레의 선반 표면 조각)만 지우고, 물건의 옆면은 판 속까지 그대로 둠
    #    (판 속에 든 부분은 새 판에 가려 안 보이고, 물건과 판이 만나는 선이 곧게 나옴. 삼각형 단위로 잘라 내면 그 자리가 톱니로 보임)
    fa, fb = c @ ea, c @ nw - dw; core = np.zeros(len(c), bool); near = np.zeros(len(c), bool); flat = np.zeros(len(c), bool); amin, amax = min(b_[0] for b_ in boxes), max(b_[1] for b_ in boxes); zmax = max(b_[3] for b_ in boxes)
    inside = ~drop & (fb > -0.03) & (fb < Bf + EXP) & (fa > amin - EXP) & (fa < amax + EXP) & (c[:, 2] > ZF + 0.03) & (c[:, 2] < zmax + EXP); na, nb, nz = np.abs(n @ ea), np.abs(n @ nw), np.abs(n[:, 2])
    for a0_, a1_, z0_, z1_ in boxes:
        nr = inside & (fa > a0_ - EXP) & (fa < a1_ + EXP) & (c[:, 2] > z0_ - EXP) & (c[:, 2] < z1_ + EXP); near |= nr; flat |= nr & ((na if a1_ - a0_ < z1_ - z0_ else nz) > 0.7)
    for a0_, a1_, z0_, z1_ in cells: m_ = inside & (fa > a0_) & (fa < a1_) & (c[:, 2] > z0_) & (c[:, 2] < z1_); core |= m_ & (fb < BP); near |= m_ & (fb < BP + EXP); flat |= m_ & (fb < BP + EXP) & (nb > 0.7)
    far = inside & ~near; fi = np.flatnonzero(far); kill = core.copy()
    if len(fi):                                                   # 판에서 먼 면이라도 한 덩어리의 넓이가 0.01 m² 가 안 되면 물건이 아니라 떠 있는 부스러기 → 지움
        cl = np.array(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(c[fi])).cluster_dbscan(0.03, 5)); big = np.zeros(len(fi), bool)
        for q_ in range(cl.max() + 1): big[cl == q_] = ar[fi[cl == q_]].sum() >= 0.01
        kill[fi[~big]] = True; far[fi[~big]] = False
    rest = np.flatnonzero(near & ~core)
    if len(rest):
        att = cKDTree(c[far]).query(c[rest], distance_upper_bound=0.05)[0] <= 0.05 if far.any() else np.zeros(len(rest), bool); kill[rest] = ~att | flat[rest]
    A0u, A1u = min(b_[0] for b_ in boxes) - 0.05, max(b_[1] for b_ in boxes) + 0.05; Z1u = max(b_[3] for b_ in boxes) + 0.05; P = []
    for k in views[::max(1, len(views) // 12)][:12]:
        D = B.depth(k); v2, u2 = np.nonzero(D[::2, ::2] > 0.2); zz = D[::2, ::2][v2, u2]; Xw = np.stack([(u2 * 2 - cx) / fx * zz, (v2 * 2 - cy) / fy * zz, zz], 1) @ T[k][:3, :3].T + T[k][:3, 3]; b = Xw @ nw - dw; a = Xw @ ea
        P.append(Xw[(a > A0u) & (a < A1u) & (b > 0.03) & (b < Bf + 0.03) & (Xw[:, 2] > ZF + 0.05) & (Xw[:, 2] < Z1u)])
    P = np.vstack(P).astype(np.float32) if P else np.zeros((0, 3), np.float32)
    info = dict(wall_sheet=w_["sheet"], depth_cm=round(Bf * 100), board_cm=round(t * 100, 1), uprights=len(u["ups"]), bays=len(u["bays"]), shelves=sum(len(b_["shelves"]) for b_ in u["bays"]), faces=len(faces), photo_faces=int(sum(f["photo_frac"] > 0.5 for f in photo)), photo_faces_all=len(photo), views=len(views), color=np.round(med).astype(int).tolist())
    if len(P) > 500:
        d0 = rc_scene([(V, F[~drop])] + sheets0).compute_distance(o3d.core.Tensor(P)).numpy(); d1 = rc_scene([(V, F[~(drop | kill)])] + sheets0 + [(bv, bf)]).compute_distance(o3d.core.Tensor(P)).numpy()
        info["depth_dist_cm"] = [round(float(np.minimum(d0, 0.05).mean()) * 100, 2), round(float(np.minimum(d1, 0.05).mean()) * 100, 2)]
        if info["depth_dist_cm"][1] > info["depth_dist_cm"][0] * GUARD: info["why"] = "바꾸면 깊이와 더 어긋남"; undone.append(info); print("  되돌림", info); continue
    drop |= kill; info["faces_removed"] = int(kill.sum()); cv2.imwrite(os.path.join(out, f"sheet_{nsheet:03d}.jpg"), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92]); np.savez(os.path.join(out, f"sheet_{nsheet:03d}.npz"), v=bv, f=bf, uv=buv)
    res["sheets"].append(dict(kind="shelf", **{k_: info[k_] for k_ in ("wall_sheet", "uprights", "bays", "shelves")})); nsheet += 1; done.append(info); print("  바꿈", info, flush=True)
res["shelves"] = done; res["shelves_skipped"] = undone; res["shelves_s"] = round(time.time() - t0, 1); np.save(os.path.join(out, "visual_drop.npy"), drop)
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float); print(f"책장 바꿈 {len(done)} · 끝 {time.time() - t0:.0f}초")
