"""평평한 판을 곧은 변의 판 + 사진 텍스쳐로: 서 있는 판(칠판 · 기둥 면)은 직사각형, 누운 판(책상 윗면)은 볼록 다각형. vt_boards.py 를 넓힌 것.
먼저 재 둔 후보(<vt 출력> 폴더의 census_small.json · census_horiz.json — census.py 참고)마다 그 자리에서 평면을 다시 맞추고, 조건을 만족하는 것만 바꿈:
  평면에서 벗어난 정도(95 %) ≤ 1.5 cm · 넓이 ≥ 0.3 m² · 짧은 변 ≥ 0.25 m · 이미 있는 판과 같은 평면이 아님(벽 조각 제외)
  · 서 있는 판: 직사각형 안이 80 % 이상 차 있음 · 누운 판: 윤곽이 볼록(볼록 껍질의 92 % 이상) · 위에 놓인 물건이 절반 이하
  · 구운 뒤: 되돌림 아님 · 사진이 절반 이상 덮음
python vt_panels.py <작업> <vt 출력> <새 출력>"""
import sys, os, json, math, shutil, glob, csv, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
import numpy as np, cv2, vtc, vt
from scipy import ndimage as ndi
CELL, OFF = vt.CELL, vt.OFF
def axes(p):
    n = p["n"]
    if p["kind"] == "wall":
        e1 = np.cross([0, 0, 1.0], n); e1 /= np.linalg.norm(e1); return e1, np.cross(n, e1)
    return p["u"], np.cross(n, p["u"])
vt.plane_axes = axes
job, src, out = sys.argv[1:4]; here = os.path.dirname(os.path.abspath(__file__)); t0 = time.time()
cands = [dict(r, hz=hz) for fn, hz in (("census_small.json", False), ("census_horiz.json", True)) for r in json.load(open(os.path.join(src, fn)))]
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out)
res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); base_sheets = [s for s in res["sheets"] if s.get("kind") not in ("board", "panel")]
# 앞서 더한 칠판 판은 빼고 다시 만듦 (같은 규칙으로 한 번에)
for i, s in enumerate(res["sheets"]):
    if s.get("kind") in ("board", "panel"):
        for e in (".npz", ".jpg"):
            f = os.path.join(out, f"sheet_{i:03d}{e}")
            if os.path.exists(f): os.remove(f)
res["sheets"] = base_sheets; nsheet = len(base_sheets)
G = vtc.read_prims(vtc.usd_path(job)); cam = vtc.cameras(job); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F)
od = np.array([[float(x) for x in r[:13]] for r in list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]])
q = od[:, 5:9]; ang = 2 * np.arccos(np.abs((q[1:] * q[:-1]).sum(1)).clip(0, 1)) / np.maximum(np.diff(od[:, 0]), 1e-4); lin = np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / np.maximum(np.diff(od[:, 0]), 1e-4)
ang, lin = np.r_[ang, ang[-1]], np.r_[lin, lin[-1]]; r_ = cam["row"]
cam["sharp"] = (1.0 / (1.0 + (ang[r_] / 0.35) ** 2 + (lin[r_] / 1.2) ** 2)).astype(np.float32).clip(0.15, 1); cam["Kf"] = od[r_, 9:13]; cam["fxf"] = float(np.median(od[:, 9]))
dc = {}
def depth_cache(k):
    if k not in dc: dc[k] = vtc.read_depth(cam["depth"][k])
    return dc[k]
scene = vtc.Scene(vtc.base_parts(G, ("Visual",))); vids = list(range(len(cam["ids"]))); small = {}
# visual_drop: 원래 판 방식이 뺀 것에서 시작 (앞서 칠판이 뺀 것은 다시 계산됨)
drop0 = os.path.join(src, "visual_drop_base.npy"); drop = np.load(drop0 if os.path.exists(drop0) else os.path.join(src, "visual_drop.npy")).copy()
def refit(b):
    """후보의 가운데 · 방향에서 시작해 그 자리의 이어진 면으로 평면을 다시 맞춤 (두 번 맞추고, 세 번째에 그 평면 위의 조각을 뽑음).
    후보 찾기는 난수(RANSAC)라 입력이 조금만 달라도 후보가 달라지지만, 같은 판 위에 떨어진 후보는 여기서 같은 평면 · 같은 조각이 됨"""
    nf = np.array(b["n"], float); nf /= np.linalg.norm(nf); mu = np.array(b["center"], float); d = float(b["d"]); g = 0.02
    Rr = 0.8 * max(b["w"], b["h"]) + 0.4                          # 조각은 후보 크기 안에서만 (나란히 놓인 책상이 한 덩어리로 붙지 않게)
    for it in range(REFIT + 1):
        p = dict(n=nf, d=d, kind="horiz" if b["hz"] else "wall", u=np.array([1.0, 0, 0]) - nf * nf[0]); p["u"] /= np.linalg.norm(p["u"]); e1, e2 = axes(p); off = c @ nf - d
        ni = np.nonzero((np.abs(off) < (0.03 if it < REFIT else 0.02)) & (n @ nf > 0.7) & (np.linalg.norm(c - mu, axis=1) < Rr))[0]
        if len(ni) < 200: return None
        x, y = c[ni] @ e1, c[ni] @ e2; xa, ya = x.min() - g, y.min() - g; W, H = int((x.max() - xa) / g) + 3, int((y.max() - ya) / g) + 3; gi, gj = ((x - xa) / g).astype(int), ((y - ya) / g).astype(int)
        occ = np.zeros((H, W)); np.add.at(occ, (gj, gi), ar[ni]); lab, k = ndi.label(ndi.binary_closing(occ > g * g * 0.3, iterations=2))
        if not k: return None
        dj, di = np.nonzero(lab); li = lab[dj, di][np.argmin((dj - (mu @ e2 - ya) / g) ** 2 + (di - (mu @ e1 - xa) / g) ** 2)]      # 가운데가 든 덩어리 (가운데가 빈칸이면 가장 가까운 덩어리)
        fs = ni[lab[gj, gi] == li]; wts = ar[fs]
        if len(fs) < 200: return None                           # (면이 몇 개뿐이면 평면을 맞출 수 없음)
        if it == REFIT: break
        mu = np.average(c[fs], 0, weights=wts)
        v3 = np.linalg.svd((c[fs] - mu) * np.sqrt(wts)[:, None], full_matrices=False)[2][2]; nf = v3 * (1.0 if v3 @ nf > 0 else -1.0); nf = nf / np.linalg.norm(nf); d = float(mu @ nf)
    return dict(p=p, nf=nf, d=d, mu=mu, e1=e1, e2=e2, off=off, m=ndi.binary_fill_holes(lab == li), xa=xa, ya=ya, W=W, H=H, area=float(wts.sum()), p95=float(np.percentile(np.abs(c[fs] @ nf - d), 95)),
                tilt=math.degrees(math.acos(min(1.0, abs(nf[2])))) if b["hz"] else math.degrees(math.asin(min(1.0, abs(nf[2])))))
REFIT = next((int(a[8:]) for a in sys.argv if a.startswith("--refit=")), 0)      # 평면을 다시 맞추는 횟수 (0 = 후보의 평면 그대로)
done, skipped, tried, used = [], [], [], []
for b in sorted(cands, key=lambda r: -r["area"]):
    r = refit(b) if b["area"] >= 0.12 else None
    if r is None: continue
    p, nf, d, mu, e1, e2, off, m, xa, ya, W, H = (r[k] for k in ("p", "nf", "d", "mu", "e1", "e2", "off", "m", "xa", "ya", "W", "H")); g = 0.02; why = None
    same = lambda tn, td: abs(float(tn @ nf)) > 0.95 and abs(td * np.sign(float(tn @ nf)) - d) < 0.05
    if any(same(tn, td) and np.linalg.norm(tm - mu) < 0.3 and 0.8 < ta / r["area"] < 1.25 for tn, td, tm, ta in tried): continue                      # 같은 조각에 떨어진 다른 후보 (씨앗만 다른 것)
    if any(same(tn, td) and np.all(np.abs([(mu - tm) @ t1, (mu - tm) @ t2]) < np.array([hw, hh]) + 0.1) for tn, td, tm, t1, t2, hw, hh in used): continue     # 이미 바꾼 판 안
    tried.append((nf, d, mu, r["area"]))
    if r["p95"] > 0.015 or r["area"] < 0.3 or min(cv2.minAreaRect(np.argwhere(m)[:, ::-1].astype(np.float32))[1]) * g < 0.25: continue
    b = dict(b, area=round(r["area"], 2), tilt_deg=round(r["tilt"], 1))
    for s in base_sheets:                                       # 이미 있는 판과 같은 평면이면 벽 · 바닥의 남은 조각 → 건드리지 않음
        ns = np.array(s["n"]); a_ = float(ns @ nf)
        if abs(a_) > 0.95 and abs(s["d"] * np.sign(a_) - d) < 0.04: why = "기존 판과 같은 평면"; break
    if why: skipped.append((b["area"], why)); continue
    if b["hz"]:                                                 # 누운 판: 볼록 다각형 (둥근 모서리도 그대로 따라감)
        pts = np.argwhere(m)[:, ::-1].astype(np.float32); hull = cv2.convexHull(pts); conv = float(m.sum() / max(cv2.contourArea(hull), 1))
        if conv < 0.92: skipped.append((b["area"], f"볼록하지 않음({conv:.2f})")); continue
        poly = cv2.approxPolyDP(hull, 1.0, True)[:, 0, :]; P = np.c_[xa + (poly[:, 0] + .5) * g, ya + (poly[:, 1] + .5) * g]; fit = conv
    else:                                                       # 서 있는 판: 직사각형
        core = m[int(H * .3):int(H * .7)].mean(0) > 0.5; cols = np.nonzero(core)[0]
        if len(cols) < 5: continue
        rows = np.nonzero(m[:, cols.min():cols.max() + 1].mean(1) > 0.5)[0]
        x0, x1, y0, y1 = xa + cols.min() * g, xa + (cols.max() + 1) * g, ya + rows.min() * g, ya + (rows.max() + 1) * g
        fit = float(m[rows.min():rows.max() + 1, cols.min():cols.max() + 1].mean()); outside = 1 - float(m[rows.min():rows.max() + 1, cols.min():cols.max() + 1].sum() / max(m.sum(), 1))
        if fit < 0.8 or outside > 0.2: skipped.append((b["area"], f"직사각형이 아님(안 {fit:.2f} · 밖 {outside:.2f})")); continue
        P = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    if 0.5 * abs(np.dot(P[:, 0], np.roll(P[:, 1], -1)) - np.dot(P[:, 1], np.roll(P[:, 0], -1))) < 0.3: continue
    sa = 0.5 * (np.dot(P[:, 0], np.roll(P[:, 1], -1)) - np.dot(P[:, 1], np.roll(P[:, 0], -1)))
    if sa < 0: P = P[::-1]
    bx0, by0 = P.min(0) - 0.1; bx1, by1 = P.max(0) + 0.1
    ch = dict(x0=bx0, y0=by0, nx=int(math.ceil((bx1 - bx0) / CELL)), ny=int(math.ceil((by1 - by0) / CELL)), own=(bx0, by0, 50.0, np.ones((1, 1), int), 1))
    R = np.zeros((ch["ny"], ch["nx"]), np.uint8); cv2.fillPoly(R, [np.round(np.c_[(P[:, 0] - bx0) / CELL - .5, (P[:, 1] - by0) / CELL - .5]).astype(np.int32)], 1); R = R > 0
    vt.classify(p, ch, scene, []); clutter = float(ch["front"][R].mean())
    if clutter > (0.5 if b["hz"] else 0.08):                    # 누운 판은 물건이 올라가 있는 게 보통이라 절반까지, 서 있는 판은 8 % 까지 — 앞을 다른 면이 가로지르면(기둥 옆면이 앞면과 만나는 곳) 톱니 모양 경계가 생김
        skipped.append((b["area"], f"위에 · 앞에 놓인 것이 많음({clutter:.2f})")); continue
    ch["fillc"] = vt.fill_candidates(p, ch); views, thr, seen, agree = vt.view_pass(p, ch, cam, vids, depth_cache); vt.decide_fill(p, ch, thr, seen, agree); vt.clean_mask(ch)
    zone = ch["zone"] & R if b["hz"] else np.zeros(R.shape, bool)
    ch["sup"] = R & (np.abs(ch["tback"]) < 0.05); fm = np.zeros(R.shape, np.uint8); fm[R & ~ch["sup"]] = 2; ch["fmode"] = fm; ch["zone"] = zone
    vt.select_views(p, ch, cam, views, small)
    need = set(ch["views"]) | set(k for k, _ in ch["held"]); fr = vt.read_frames(cam["video"], [cam["row"][k] for k in need]); photos = {k: fr[int(cam["row"][k])] for k in need if int(cam["row"][k]) in fr}
    vt.bake(p, ch, cam, photos, small)
    info = dict(kind="panel", lying=bool(b["hz"]), n=nf.tolist(), d=d, area=round(float(abs(sa)), 2), corners=len(P), fit=round(fit, 2), clutter=round(clutter, 2), tilt_deg=b["tilt_deg"], z=round(float(mu[2]), 2), photo_frac=round(ch["photo_frac"], 2),
                views=len(ch["views"]), score=ch["score"], rolled_back=bool(ch["rolled_back"]), holes=[], fill_photo_m2=0.0, fill_color_m2=round(float((fm == 2).sum() * CELL * CELL), 2), offplane_m2=round(ch.get("offplane_cells", 0) * CELL * CELL, 2), reverted_m2=round(ch.get("reverted_m2", 0.0), 2), center=np.round(mu, 2).tolist())
    if ch["rolled_back"] or ch["photo_frac"] < 0.5: skipped.append((b["area"], f"구운 결과가 조건 미달(되돌림 {ch['rolled_back']} · 사진 {ch['photo_frac']:.2f})")); continue
    cen = P.mean(0); XY = np.vstack([cen, P]); v = (nf * (d + OFF))[None] + XY[:, :1] * e1 + XY[:, 1:] * e2; k_ = len(P)
    f = np.array([[0, 1 + i, 1 + (i + 1) % k_] for i in range(k_)]); uv = np.c_[(XY[:, 0] - bx0) / (ch["nx"] * CELL), (XY[:, 1] - by0) / (ch["ny"] * CELL)]
    Rin = ndi.binary_erosion(R, iterations=1); cx, cy = np.floor((c @ e1 - bx0) / CELL).astype(int), np.floor((c @ e2 - by0) / CELL).astype(int); ok = (cx >= 0) & (cx < ch["nx"]) & (cy >= 0) & (cy < ch["ny"])
    inside = np.zeros(len(c), bool); inside[ok] = Rin[cy[ok], cx[ok]]; kill = inside & ((np.abs(off) < 0.012) | ((n @ nf > 0.5) & (np.abs(off) < 0.03))); drop |= kill; info["faces_removed"] = int(kill.sum())
    cv2.imwrite(os.path.join(out, f"sheet_{nsheet:03d}.jpg"), ch["tex"][:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90]); np.savez(os.path.join(out, f"sheet_{nsheet:03d}.npz"), v=v.astype(np.float32), f=f, uv=uv.astype(np.float32))
    res["sheets"].append(info); done.append(info); nsheet += 1; pc_ = 0.5 * (P.min(0) + P.max(0)); used.append((nf, d, nf * d + pc_[0] * e1 + pc_[1] * e2, e1, e2, 0.5 * np.ptp(P[:, 0]), 0.5 * np.ptp(P[:, 1])))
    print("바꿈:", "누운 판" if b["hz"] else "서 있는 판", {k: info[k] for k in ("area", "corners", "fit", "clutter", "photo_frac", "views", "score", "center")})
if not os.path.exists(os.path.join(out, "visual_drop_base.npy")): shutil.copy(os.path.join(src, "visual_drop_base.npy") if os.path.exists(drop0) else os.path.join(src, "visual_drop.npy"), os.path.join(out, "visual_drop_base.npy"))
np.save(os.path.join(out, "visual_drop.npy"), drop); res["panels"] = done; res["panels_skipped"] = [dict(area=a, why=w) for a, w in skipped]; res["panels_s"] = round(time.time() - t0, 1)
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
print("바꾼 판", len(done), "· 건너뜀", len(skipped), {w.split("(")[0]: sum(1 for _, x in skipped if x.split("(")[0] == w.split("(")[0]) for _, w in skipped}, "· 걸린 시간", res["panels_s"], "초")
