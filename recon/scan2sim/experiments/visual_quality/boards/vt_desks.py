"""책상 · 탁자 윗판을 곧은 판(두께 있는 판) + 사진 텍스쳐로 바꿈.
python vt_desks.py <작업> <vt 출력(바탕)> <새 출력> [--dry] [--pic=지도.png] [--people=0-150,...]
찾는 법 (메쉬가 아니라 깊이 원본에서 — 책장과 같은 까닭): 위를 보는 깊이 점을 위에서 내려다본 지도(1 cm 칸, 높이 1 cm 겹)에 쌓음
 → 높이 55 ~ 95 cm 에서 점이 몰린 높이 = 윗판 높이 → 그 높이(±2 cm)의 지도에서 이어진 덩어리 = 윗판 (물건이 가린 구멍 · 가장자리 흠은 메움)
 → 윤곽을 곧은 변의 다각형으로(덩어리의 긴 방향에 12도 안으로 나란한 변은 그 방향으로 곧게 맞춤, 나머지는 그대로 = 둥근 모서리는 깎은 모서리로).
만드는 것: 윗면(사진 — vt.py 의 굽기를 그대로 씀: 사진끼리 자리를 맞추고, 안 쓴 사진으로 검사해 나쁘면 되돌림) + 옆면 · 아랫면(스캔 색). 다리는 건드리지 않음.
 전에 만든 누운 판(vt_panels.py)에는 옆면 · 아랫면만 달아 줌.
지우는 것 · 지키는 것은 책장과 같음(facebake.clean_kill · 깊이 점 평균 거리 1.25배)."""
import sys, os, json, math, shutil, time, glob
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, open3d as o3d, vtc, vt, facebake
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DRY = "--dry" in sys.argv; t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); ZF = float(np.median(G["FloorFill"][0][:, 2])) if "FloorFill" in G else 0.0
res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); cam0 = vtc.cameras(job); N = len(cam0["T"]); KI = np.arange(N); people = np.zeros(N, bool)
for r_ in opt("people", "").split(","):
    if not r_: continue
    a_, b_ = r_.split("-"); people |= (KI >= int(a_)) & (KI <= int(b_))
fl = [s_ for s_ in res["sheets"] if s_.get("kind") == "horiz" and abs(s_["n"][2]) > 0.9 and abs(s_["d"]) < 0.3]; ZFL = float(max(fl, key=lambda s_: s_.get("area", 0))["d"]) * float(np.sign(max(fl, key=lambda s_: s_.get("area", 0))["n"][2])) if fl else ZF
B = facebake.Baker(job, people); T = B.T; w, h, fx, fy, cx, cy = B.w, B.h, B.fx, B.fy, B.cx, B.cy; uu, vv = np.meshgrid(np.arange(w), np.arange(h))
RES, Z0, Z1, BAND, AMIN, TH, EXP, GUARD, FILLMIN, BANDZ = 0.01, 0.55, 0.95, 0.02, 0.25, 0.025, 0.04, 1.25, 0.70, 0.15       # 칸 · 윗판 높이 범위 · 높이 띠 · 가장 작은 넓이 · 판 두께 · 지우는 범위 · 깊이 지킴 · 곧게 맞추는 각 · 가장자리

# 1) 위를 보는 깊이 점을 지도에 쌓음
Cc = T[:, :2, 3]; x0, y0 = Cc.min(0) - 1.5; x1, y1 = Cc.max(0) + 1.5; Wm, Hm = int((x1 - x0) / RES), int((y1 - y0) / RES); NZ = int(round((Z1 - Z0) / 0.01)); vol = np.zeros((NZ, Hm, Wm), np.uint16)
for k in range(0, N, 2):
    if people[k]: continue
    D = B.depth(k); X = np.stack([(uu - cx) / fx * D, (vv - cy) / fy * D, D], -1); ok = D > 0.2; dx = X[1:-1, 2:] - X[1:-1, :-2]; dy = X[2:, 1:-1] - X[:-2, 1:-1]; nn = np.cross(dx, dy); ln = np.linalg.norm(nn, axis=-1)
    good = ok[1:-1, 1:-1] & ok[1:-1, 2:] & ok[1:-1, :-2] & ok[2:, 1:-1] & ok[:-2, 1:-1] & (ln > 1e-9) & (np.abs(dx[..., 2]) < 0.03) & (np.abs(dy[..., 2]) < 0.03)
    P = X[1:-1, 1:-1][good]; nn = nn[good] / ln[good][:, None]; nn[(nn * P).sum(1) > 0] *= -1; P = P @ T[k][:3, :3].T + T[k][:3, 3]; nz_ = (nn @ T[k][:3, :3].T)[:, 2]
    m = (nz_ > 0.9) & (P[:, 2] > ZFL + Z0) & (P[:, 2] < ZFL + Z1 - 1e-3) & (P[:, 0] > x0) & (P[:, 0] < x1 - RES) & (P[:, 1] > y0) & (P[:, 1] < y1 - RES)
    np.add.at(vol, (np.clip(((P[m, 2] - ZFL - Z0) / 0.01).astype(int), 0, NZ - 1), ((P[m, 1] - y0) / RES).astype(int), ((P[m, 0] - x0) / RES).astype(int)), 1)
zh = vol.reshape(NZ, -1).astype(np.float64).sum(1); print(f"지도 쌓음 {time.time() - t0:.0f}초", flush=True)

# 2) 윗판 높이 → 덩어리 → 네모(들). 책상 윗판은 네모이고, 윤곽이 패인 곳은 물건이 가려 못 본 자리로 봄.
def fit_rect(m):
    """덩어리를 가장 꽉 채우는 네모: 방향은 가장 작은 둘레 네모, 변의 자리는 '그 줄의 40 % 넘게 찬' 범위 (삐죽 나온 것은 빠짐) → (꼭짓점 4×2 화소, 축 2×2, 찬 비율)"""
    pts = np.argwhere(m)[:, ::-1].astype(np.float32)
    if len(pts) < 50: return None
    (_, _), (_, _), th = cv2.minAreaRect(pts); a = math.radians(th); R2 = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]]); q = pts @ R2.T; lo = np.floor(q.min(0)); g = np.zeros((int(q[:, 1].max() - lo[1]) + 2, int(q[:, 0].max() - lo[0]) + 2), bool)
    g[(q[:, 1] - lo[1]).astype(int), (q[:, 0] - lo[0]).astype(int)] = True; g = ndi.binary_closing(g, iterations=1); cols = np.flatnonzero(g.mean(0) > 0.4)
    if len(cols) < 5: return None
    rows = np.flatnonzero(g[:, cols.min():cols.max() + 1].mean(1) > 0.4)
    if len(rows) < 5: return None
    cols = np.flatnonzero(g[rows.min():rows.max() + 1].mean(0) > 0.4); xa, xb, ya, yb = lo[0] + cols.min(), lo[0] + cols.max() + 1, lo[1] + rows.min(), lo[1] + rows.max() + 1
    inner = g[rows.min():rows.max() + 1, cols.min():cols.max() + 1]; return np.array([[xa, ya], [xb, ya], [xb, yb], [xa, yb]]) @ R2, R2, float(inner.mean() * inner.sum() / max(g.sum(), 1))       # 찬 비율 × 네모 안에 든 비율 (네모 밖으로 삐져나온 것이 많으면 낮음)
def split_rects(m, depth=0):
    """덩어리가 네모 하나로 잘 안 차면(찬 비율 0.85 아래) 긴 방향 · 짧은 방향의 곧은 선으로 둘로 나눠 봄 (맞붙은 책상 여럿). 가장 잘 차는 나눔을 고르고, 0.08 넘게 좋아질 때만 나눔. 두 번까지."""
    r = fit_rect(m)
    if r is None: return []
    if r[2] >= 0.85 or depth >= 2: return [m]
    yy, xx = np.nonzero(m); q = np.c_[xx, yy] @ r[1].T; best = None
    for ax in (0, 1):
        for cut in np.arange(q[:, ax].min() + 25, q[:, ax].max() - 25, 3):
            A = np.zeros_like(m); B_ = np.zeros_like(m); sel = q[:, ax] < cut; A[yy[sel], xx[sel]] = True; B_[yy[~sel], xx[~sel]] = True; ra, rb = fit_rect(A), fit_rect(B_)
            if ra is None or rb is None or A.sum() * RES * RES < AMIN or B_.sum() * RES * RES < AMIN: continue
            sc = (ra[2] * A.sum() + rb[2] * B_.sum()) / m.sum()
            if best is None or sc > best[0]: best = (sc, A, B_)
    if best is None or best[0] < r[2] + 0.08: return [m]
    return split_rects(best[1], depth + 1) + split_rects(best[2], depth + 1)
desks = []; taken = np.zeros((Hm, Wm), bool); zs = ndi.uniform_filter1d(zh, 3)
for iz in np.argsort(-zs):
    if zs[iz] < 0.08 * zs.max(): break
    if any(abs(iz - d_["iz"]) < 4 for d_ in desks) or iz < 2 or iz >= NZ - 2: continue
    band = vol[iz - 2:iz + 3].sum(0).astype(np.float32); thr = max(3.0, 0.05 * float(np.percentile(band[band > 0], 95))); m = ndi.binary_closing(band > thr, iterations=3)
    m = ndi.binary_opening(ndi.binary_fill_holes(m), iterations=5); m = ndi.binary_fill_holes(ndi.binary_closing(np.pad(m, 20), iterations=15)[20:-20, 20:-20]) & ~taken; lab, k = ndi.label(m); first = True
    for q in range(1, k + 1):
        reg = lab == q
        if reg.sum() * RES * RES < AMIN: continue
        for sub in split_rects(reg):
            r = fit_rect(sub)
            if r is None or r[2] < FILLMIN: continue
            P2 = r[0] * RES + [x0, y0] + RES / 2
            if 0.5 * (np.dot(P2[:, 0], np.roll(P2[:, 1], -1)) - np.dot(P2[:, 1], np.roll(P2[:, 0], -1))) < 0: P2 = P2[::-1]
            zz = ZFL + Z0 + (np.arange(iz - 2, iz + 3) + .5) * 0.01; wz = vol[iz - 2:iz + 3][:, sub].sum(1).astype(float); zt = float((zz * wz).sum() / max(wz.sum(), 1)); sz = sorted([float(np.linalg.norm(P2[1] - P2[0])), float(np.linalg.norm(P2[2] - P2[1]))], reverse=True)
            if sz[0] * sz[1] < AMIN or sz[1] < 0.3: continue
            desks.append(dict(iz=int(iz), ztop=zt, area=round(sz[0] * sz[1], 2), poly=P2, fill=round(r[2], 2), size=[round(sz[0], 2), round(sz[1], 2)], R2=r[1]))
        taken |= ndi.binary_dilation(reg, iterations=3)
desks.sort(key=lambda d_: -d_["area"])
for d_ in desks: print(f"  윗판 후보: 높이 {(d_['ztop'] - ZFL) * 100:.1f} cm · 크기 {d_['size']} m · 네모 안이 찬 비율 {d_['fill']} · 가운데 {np.round(d_['poly'].mean(0), 2).tolist()}")
if opt("pic", ""):
    im = np.zeros((Hm, Wm, 3), np.uint8); im[..., 1] = (np.clip(vol.sum(0) / max(np.percentile(vol.sum(0)[vol.sum(0) > 0], 90), 1), 0, 1) * 160).astype(np.uint8)
    for d_ in desks: cv2.polylines(im, [np.round((d_["poly"] - [x0, y0]) / RES).astype(np.int32)], True, (255, 255, 255), 1)
    cv2.imwrite(opt("pic", ""), im[::-1][:, :, ::-1])
print(f"윗판 후보 {len(desks)} · {time.time() - t0:.0f}초", flush=True)
if DRY: sys.exit()
if not desks:                                                     # 하나도 없어도 출력은 만든다 (다음 단계가 이 폴더에서 이어 감 — run_all.py)
    if os.path.isdir(out): shutil.rmtree(out)
    shutil.copytree(src, out); res["desks"] = []; res["desks_s"] = round(time.time() - t0, 1); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float); sys.exit()

# 3) 판마다: 이미 판이 있으면 건너뜀 → 윗면 굽기 → 판 · 지우기 · 지킴
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); nsheet = len(res["sheets"]); done, undone = [], []; zc = np.array([0, 0, 1.0])
sheets0 = [(s_["v"], s_["f"]) for s_ in (np.load(f_) for f_ in sorted(glob.glob(os.path.join(src, "sheet_*.npz"))))]; lying, shelf_v = [], []
for i, s_ in enumerate(res["sheets"]):
    if s_.get("kind") == "panel" and s_.get("lying"): lying.append(np.load(os.path.join(src, f"sheet_{i:03d}.npz"))["v"])
    if s_.get("kind") == "shelf": shelf_v.append(np.load(os.path.join(src, f"sheet_{i:03d}.npz"))["v"])
def rc_scene(parts):
    sc = o3d.t.geometry.RaycastingScene()
    for v_, f_ in parts:
        if len(f_): sc.add_triangles(o3d.core.Tensor(np.asarray(v_, np.float32)), o3d.core.Tensor(np.asarray(f_, np.uint32)))
    return sc
def outside_ok(pm, zt):
    """판 바깥(EXP 안)의 평평한 면을 지워도 되는 곳: 깊이 원본에 그 높이의 윗면이 없는 곳.
    원래 메쉬는 실제 책상보다 사방으로 2 cm 쯤 부풀어 있어 판 밖에 얇은 테두리가 남아 떠 보인다 → 지움. 원본에 윗면이 있는 곳(책상이 판보다 더 이어짐 — 물건에 가려 네모가 짧게 잡힌 끝)은 남김(지우면 흰 틈)."""
    iz = int(np.clip(round((zt - ZFL - Z0) / 0.01), 2, NZ - 3)); band = vol[iz - 2:iz + 3].sum(0); ev = ndi.binary_opening(band > max(3.0, 0.05 * float(np.percentile(band[band > 0], 95))), iterations=2); keep = ev & ~ndi.binary_dilation(pm, iterations=2)
    keepf = np.zeros(len(c), bool); keepf[fin] = keep[fij[fin, 1], fij[fin, 0]]; return ~(keepf & (np.abs(n[:, 2]) > 0.7))
def under_band(cand, zt, P2):
    """책상을 통째로 다루기: 윗판 바로 아래 띠(판 밑 15 cm 까지)에는 뭉개진 윗판이 여러 겹으로 늘어져 있다. 그 띠에 남은 원래 면은
    '그 책상을 가장 잘 본 한 구간'의 깊이가 2 cm 안으로 맞는다고 한 것(그때 실제로 보인 면 — 다리 윗부분 · 의자 등받이 · 옆판)만 남기고 모두 지움.
    구간은 많이 본 차례로 셋까지 보되, 면마다 그 면을 화면에 세 번 넘게 담은 첫 구간의 판정을 따름. 어느 구간도 담지 못한 면은 지움(본 적 없는 책상 밑).
    (여러 구간을 한꺼번에 세면 안 됨: 어긋난 층마다 자기를 받쳐 주는 구간이 있어 모두 '맞음'이 된다 — facebake.phantom 이 못 지운 까닭)"""
    idx = np.flatnonzero(cand & (c[:, 2] > zt - TH - BANDZ) & (c[:, 2] < zt + 0.01)); out_ = np.zeros(len(c), bool)
    if not len(idx): return out_
    ctr = P2.mean(0); rad = float(np.linalg.norm(P2 - ctr, axis=1).max()) + 0.2; decided = np.zeros(len(idx), bool); keep = np.zeros(len(idx), bool)
    for ks in facebake.passes(B, ctr, rad, zt - 0.35, zt + 0.05):
        iv, ht = facebake.pass_hits(B, c[idx], ks); new = ~decided & (iv >= 3); keep[new] = ht[new] >= 2; decided |= new
    # 다리는 판까지 이어져야 함: 띠 바로 아래(5 cm)에 남아 있는 면의 위쪽에 있는 서 있는 면은 그 구간이 못 봤어도 남김 (안 그러면 다리 윗부분이 지워져 판이 떠 보임)
    below = cand & (c[:, 2] > zt - TH - BANDZ - 0.05) & (c[:, 2] <= zt - TH - BANDZ); sup = np.zeros((Hm, Wm), bool); sup[fij[below & fin, 1], fij[below & fin, 0]] = True; sup = ndi.binary_dilation(sup, iterations=6)
    okf = fin[idx]; col_ = np.zeros(len(idx), bool); col_[okf] = sup[fij[idx[okf], 1], fij[idx[okf], 0]]; keep |= col_ & (np.abs(n[idx, 2]) < 0.6)
    out_[idx] = ~keep; return out_
def skirt(P2, zt):
    """윗판의 옆면 · 아랫면 (두께 TH)"""
    nq = len(P2); vt_ = np.c_[P2, np.full(nq, zt)]; vb_ = np.c_[P2, np.full(nq, zt - TH)]; vs = [vb_]; fs = [facebake.earclip(P2)[:, ::-1]]; base = nq
    for a_ in range(nq):
        b_ = (a_ + 1) % nq; vs.append(np.array([vt_[a_], vt_[b_], vb_[b_], vb_[a_]])); fs.append(np.array([[0, 2, 1], [0, 3, 2]]) + base); base += 4
    return np.vstack(vs).astype(np.float32), np.vstack(fs)
def save_skirt(sv, sf, col, info):
    global nsheet
    cv2.imwrite(os.path.join(out, f"sheet_{nsheet:03d}.jpg"), np.tile(np.asarray(col, np.uint8)[::-1], (4, 4, 1)), [cv2.IMWRITE_JPEG_QUALITY, 95]); np.savez(os.path.join(out, f"sheet_{nsheet:03d}.npz"), v=sv, f=sf, uv=np.full((len(sv), 2), 0.5, np.float32))
    res["sheets"].append(dict(kind="desk_skirt", **info)); nsheet += 1
vt.plane_axes = lambda p: (p["u"], np.cross(p["n"], p["u"]))       # 누운 판의 축 = 세계 x · y (vt_panels.py 와 같음)
camv = B.cam; camv["sharp"] = B.sharp.astype(np.float32); camv["Kf"] = B.Kf; camv["fxf"] = float(np.median(B.Kf[:, 0])); vids = [int(k) for k in np.flatnonzero(~people)]; scene = vtc.Scene(vtc.base_parts(G, ("Visual",))); small = {}
fij = np.floor((c[:, :2] - [x0, y0]) / RES).astype(int); fin = (fij[:, 0] >= 0) & (fij[:, 0] < Wm) & (fij[:, 1] >= 0) & (fij[:, 1] < Hm)
for d_ in desks:
    P2, zt, R2 = d_["poly"], d_["ztop"], d_["R2"]; info = dict(height_cm=round((zt - ZFL) * 100, 1), area=d_["area"], size=d_["size"], corners=len(P2), center=np.round(P2.mean(0), 2).tolist())
    pm = np.zeros((Hm, Wm), np.uint8); cv2.fillPoly(pm, [np.round((P2 - [x0, y0]) / RES - .5).astype(np.int32)], 1); pm = pm > 0
    if any(abs(float(np.median(lv[:, 2])) - zt) < 0.04 and lv[:, 0].min() < P2[:, 0].mean() < lv[:, 0].max() and lv[:, 1].min() < P2[:, 1].mean() < lv[:, 1].max() for lv in lying): info["why"] = "이미 판으로 바뀐 윗면"; undone.append(info); continue
    if any(sv[:, 0].min() < P2[:, 0].mean() < sv[:, 0].max() and sv[:, 1].min() < P2[:, 1].mean() < sv[:, 1].max() for sv in shelf_v): info["why"] = "책장 안의 선반"; undone.append(info); continue
    # 윗면 사진: 바닥 · 벽 · 칠판에 쓰는 굽기(vt.py — 사진끼리 자리를 맞추고, 굽는 데 안 쓴 사진으로 검사해 나쁘면 되돌림)를 그대로 씀.
    # (처음에는 facebake 로 조각조각 구웠는데, 넓고 무늬 없는 윗면에서는 사진이 면 안에서 미끄러져 전선 구멍이 두 번 찍혔다 — 깊이 맞춤만으로는 면 안의 어긋남을 못 잡음)
    p = dict(n=zc.copy(), d=zt, kind="horiz", u=np.array([1.0, 0, 0])); bx0, by0 = P2.min(0) - 0.1; bx1, by1 = P2.max(0) + 0.1
    ch = dict(x0=bx0, y0=by0, nx=int(math.ceil((bx1 - bx0) / vt.CELL)), ny=int(math.ceil((by1 - by0) / vt.CELL)), own=(bx0, by0, 50.0, np.ones((1, 1), int), 1))
    Rm = np.zeros((ch["ny"], ch["nx"]), np.uint8); cv2.fillPoly(Rm, [np.round(np.c_[(P2[:, 0] - bx0) / vt.CELL - .5, (P2[:, 1] - by0) / vt.CELL - .5]).astype(np.int32)], 1); Rm = Rm > 0
    vt.classify(p, ch, scene, []); ch["fillc"] = vt.fill_candidates(p, ch); views, thr_, seen, agree = vt.view_pass(p, ch, camv, vids, B.depth); vt.decide_fill(p, ch, thr_, seen, agree); vt.clean_mask(ch)
    zone = ch["zone"] & Rm; ch["sup"] = Rm & (np.abs(ch["tback"]) < 0.05); fm = np.zeros(Rm.shape, np.uint8); fm[Rm & ~ch["sup"]] = 2; ch["fmode"] = fm; ch["zone"] = zone
    vt.select_views(p, ch, camv, views, small); need = set(ch["views"]) | set(k for k, _ in ch["held"]); fr = vt.read_frames(camv["video"], [camv["row"][k] for k in need]); photos = {k: fr[int(camv["row"][k])] for k in need if int(camv["row"][k]) in fr}
    vt.bake(p, ch, camv, photos, small); info.update(photo_frac=round(ch["photo_frac"], 2), views=len(ch["views"]), score=[round(x_, 3) for x_ in ch["score"]] if ch["score"] else None, rolled_back=bool(ch["rolled_back"]))
    if ch["rolled_back"] or ch["photo_frac"] < 0.5: info["why"] = "구운 사진이 조건 미달(되돌림 또는 사진이 절반도 안 덮음)"; undone.append(info); continue
    tex = ch["tex"]; nq = len(P2); tv = np.c_[P2, np.full(nq, zt + 0.002)].astype(np.float32); tf = facebake.earclip(P2); tuv = np.c_[(P2[:, 0] - bx0) / (ch["nx"] * vt.CELL), (P2[:, 1] - by0) / (ch["ny"] * vt.CELL)].astype(np.float32)
    sv, sf = skirt(P2, zt); bv, bf = np.vstack([tv, sv]), np.vstack([tf, sf + nq]); near_v = (np.abs(V[:, 2] - zt) < 0.05) & (np.linalg.norm(V[:, :2] - P2.mean(0), axis=1) < max(d_["size"]) * 0.8 + 0.3); scol = np.clip(np.median(C[near_v], 0) * 255, 0, 255).astype(np.uint8) if near_v.any() else np.array([170, 150, 120], np.uint8)
    # 지울 면
    pmn = ndi.binary_dilation(pm, iterations=int(EXP / RES)); inpl = np.zeros(len(c), bool); inpl[fin] = pmn[fij[fin, 1], fij[fin, 0]]; inside = ~drop & inpl & (c[:, 2] > zt - TH - 0.25) & (c[:, 2] < zt + 0.6)
    near = inside & (c[:, 2] > zt - TH - EXP) & (c[:, 2] < zt + EXP); flat = near & (np.abs(n[:, 2]) > 0.7); kill = facebake.clean_kill(c, ar, inside, near, flat) & near
    kill &= outside_ok(pm, zt)
    kill |= under_band(inside & ~kill, zt, P2)
    P = []
    for k in list(ch["views"])[:12]:
        D = B.depth(k); v2, u2 = np.nonzero(D[::2, ::2] > 0.2); zz = D[::2, ::2][v2, u2]; Xw = np.stack([(u2 * 2 - cx) / fx * zz, (v2 * 2 - cy) / fy * zz, zz], 1) @ T[k][:3, :3].T + T[k][:3, 3]
        ij = np.floor((Xw[:, :2] - [x0, y0]) / RES).astype(int); okp = (ij[:, 0] >= 0) & (ij[:, 0] < Wm) & (ij[:, 1] >= 0) & (ij[:, 1] < Hm); sel = np.zeros(len(Xw), bool); sel[okp] = pmn[ij[okp, 1], ij[okp, 0]]; P.append(Xw[sel & (np.abs(Xw[:, 2] - zt) < 0.06)])
    P = np.vstack(P).astype(np.float32) if P else np.zeros((0, 3), np.float32)
    if len(P) > 500:
        d0 = rc_scene([(V, F[~drop])] + sheets0).compute_distance(o3d.core.Tensor(P)).numpy(); d1 = rc_scene([(V, F[~(drop | kill)])] + sheets0 + [(bv, bf)]).compute_distance(o3d.core.Tensor(P)).numpy()
        info["depth_dist_cm"] = [round(float(np.minimum(d0, 0.05).mean()) * 100, 2), round(float(np.minimum(d1, 0.05).mean()) * 100, 2)]
        if info["depth_dist_cm"][1] > info["depth_dist_cm"][0] * GUARD: info["why"] = "바꾸면 깊이와 더 어긋남"; undone.append(info); continue
    drop |= kill; info["faces_removed"] = int(kill.sum()); cv2.imwrite(os.path.join(out, f"sheet_{nsheet:03d}.jpg"), tex[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90]); np.savez(os.path.join(out, f"sheet_{nsheet:03d}.npz"), v=tv, f=tf, uv=tuv)
    res["sheets"].append(dict(kind="desk", **info)); nsheet += 1; save_skirt(sv, sf, scol, dict(of_sheet=nsheet - 1)); done.append(info); print("  바꿈", info, flush=True)
# 4) 전에 만든 누운 판(윗면만 있는 얇은 판)에는 옆면 · 아랫면을 달아 두께 있는 판으로 만들고, 둘레의 뭉개진 원래 면을 같은 규칙으로 지움
for i, s_ in enumerate(res["sheets"][:len(sheets0)]):
    if not (s_.get("kind") == "panel" and s_.get("lying")): continue
    sh = np.load(os.path.join(src, f"sheet_{i:03d}.npz")); P2 = sh["v"][1:, :2].astype(float); zt = float(np.median(sh["v"][:, 2])); nq = len(P2)
    if 0.5 * (np.dot(P2[:, 0], np.roll(P2[:, 1], -1)) - np.dot(P2[:, 1], np.roll(P2[:, 0], -1))) < 0: P2 = P2[::-1]
    pm = np.zeros((Hm, Wm), np.uint8); cv2.fillPoly(pm, [np.round((P2 - [x0, y0]) / RES - .5).astype(np.int32)], 1); pm = pm > 0; pmn = ndi.binary_dilation(pm, iterations=int(EXP / RES))
    near_v = (np.abs(V[:, 2] - zt) < 0.05) & (np.linalg.norm(V[:, :2] - P2.mean(0), axis=1) < np.ptp(P2, axis=0).max()); col = np.clip(np.median(C[near_v], 0) * 255, 0, 255).astype(np.uint8) if near_v.any() else np.array([170, 150, 120], np.uint8)
    bv, bf = skirt(P2, zt); inpl = np.zeros(len(c), bool); inpl[fin] = pmn[fij[fin, 1], fij[fin, 0]]; inside = ~drop & inpl & (c[:, 2] > zt - TH - 0.25) & (c[:, 2] < zt + 0.6)
    near = inside & (c[:, 2] > zt - TH - EXP) & (c[:, 2] < zt + EXP); kill = facebake.clean_kill(c, ar, inside, near, near & (np.abs(n[:, 2]) > 0.7)) & near
    kill &= outside_ok(pm, zt)
    kill |= under_band(inside & ~kill, zt, P2)
    drop |= kill
    info = dict(of_sheet=i, height_cm=round((zt - ZFL) * 100, 1), corners=nq, faces_removed=int(kill.sum())); save_skirt(bv, bf, col, info); done.append(dict(skirt=True, **info)); print("  옆면 · 아랫면을 닮", info, flush=True)
for i_ in undone: print("  안 바꿈", i_)
res["desks"] = done; res["desks_skipped"] = undone; res["desks_s"] = round(time.time() - t0, 1); np.save(os.path.join(out, "visual_drop.npy"), drop)
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float); print(f"윗판 바꿈 {len(done)} · 끝 {time.time() - t0:.0f}초")
