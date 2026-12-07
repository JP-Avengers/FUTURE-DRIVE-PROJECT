"""평평한 판을 곧은 변의 판 + 사진 텍스쳐로: 서 있는 판(칠판 · 기둥 면)은 직사각형, 누운 판(책상 윗면)은 볼록 다각형. vt_boards.py 를 넓힌 것.
먼저 재 둔 후보(census_small.json · census_horiz.json)에서 조건을 만족하는 것만 바꿈:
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
cands = [dict(r, hz=hz) for fn, hz in (("census_small.json", False), ("census_horiz.json", True)) for r in json.load(open(os.path.join(here, fn)))]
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
PLANES = vt.find_planes(c, n, ar, lambda s: None)[0]            # 이웃한 직각 면과 같은 선에서 만나게 하려고 (직육면체의 모서리)
# visual_drop: 원래 판 방식이 뺀 것에서 시작 (앞서 칠판이 뺀 것은 다시 계산됨)
drop0 = os.path.join(src, "visual_drop_base.npy"); drop = np.load(drop0 if os.path.exists(drop0) else os.path.join(src, "visual_drop.npy")).copy()
done, skipped, used = [], [], []
for b in sorted(cands, key=lambda r: -r["area"]):
    nf = np.array(b["n"], float); nf /= np.linalg.norm(nf); mu = np.array(b["center"], float); d = float(b["d"]); why = None
    if b["area"] < 0.12: continue
    if any(abs(float(pn @ nf)) > 0.95 and abs(pd * np.sign(float(pn @ nf)) - float(mu @ nf)) < 0.05 and np.all(np.abs(np.array([(mu - po) @ pe1, (mu - po) @ pe2])) < np.array([hw, hh]) + 0.1) for pn, pd, po, pe1, pe2, hw, hh in used): continue
    hz = b["hz"]; kind = "horiz" if hz else "wall"
    for it in range(2):                                         # 그 자리의 이어진 면으로 평면을 다시 맞춤 (두 번)
        off = c @ nf - d; p = dict(n=nf, d=d, kind=kind, u=np.array([1.0, 0, 0]) - nf * nf[0]); p["u"] /= np.linalg.norm(p["u"]); e1, e2 = axes(p)
        near = (np.abs(off) < (0.03 if it == 0 else 0.02)) & (n @ nf > 0.7) & (np.linalg.norm(c - mu, axis=1) < 1.8)
        if near.sum() < 200: break
        g = 0.02; ni = np.nonzero(near)[0]; x, y, w = c[ni] @ e1, c[ni] @ e2, ar[ni]; xa, ya = x.min() - g, y.min() - g; W, H = int((x.max() - xa) / g) + 3, int((y.max() - ya) / g) + 3
        gi, gj = ((x - xa) / g).astype(int), ((y - ya) / g).astype(int); occ = np.zeros((H, W)); np.add.at(occ, (gj, gi), w); m = ndi.binary_closing(occ > g * g * 0.3, iterations=2)
        lab, k = ndi.label(m); ci, cj = int((mu @ e1 - xa) / g), int((mu @ e2 - ya) / g); sizes = np.bincount(lab.ravel()); sizes[0] = 0
        li = lab[np.clip(cj, 0, H - 1), np.clip(ci, 0, W - 1)]
        if not li:                                              # 가운데가 빈칸이면 가장 가까운 덩어리
            dj, di = np.nonzero(lab); li = lab[dj, di][np.argmin((dj - cj) ** 2 + (di - ci) ** 2)] if len(dj) else 0
        if not li: break
        fs = ni[lab[gj, gi] == li]; wts = ar[fs]; mu = np.average(c[fs], 0, weights=wts); _, _, vh = np.linalg.svd((c[fs] - mu) * np.sqrt(wts)[:, None], full_matrices=False)
        nn = vh[2] * (1 if vh[2] @ nf > 0 else -1); nf = nn / np.linalg.norm(nn); d = float(mu @ nf)
    else:
        resid = np.abs((c[fs] - mu) @ nf); p95 = float(np.percentile(resid, 95)); area = float(wts.sum()); m = ndi.binary_fill_holes(lab == li)
        if p95 > 0.015 or area < 0.3: continue
        for s_ in base_sheets:                                  # 이미 있는 판과 같은 평면이면 벽 · 바닥의 남은 조각 → 건드리지 않음
            ns = np.array(s_["n"]); a_ = float(ns @ nf)
            if abs(a_) > 0.95 and abs(s_["d"] * np.sign(a_) - d) < 0.04: why = "기존 판과 같은 평면"; break
        if why: skipped.append((round(area, 2), why)); continue
        off = c @ nf - d; b = dict(b, area=round(area, 2), tilt_deg=round(math.degrees(math.acos(min(1.0, abs(nf[2])))) if hz else math.degrees(math.asin(min(1.0, abs(nf[2])))), 1))
        pass
    if "resid" not in dir() or near.sum() < 200 or not li: continue
    del resid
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
        snapped = 0; ym = 0.5 * (y0 + y1)
        for q in PLANES:                                        # 판의 왼쪽 · 오른쪽 변이 직각으로 만나는 면의 선에서 8 cm 안이면 그 선에 맞춤 → 면끼리 비스듬히 엇갈려 톱니가 생기지 않음
            qn = q["n"]
            if abs(float(qn @ nf)) > 0.3 or abs(qn[2]) > 0.3 or abs(float(qn @ e1)) < 0.5: continue
            xq = (q["d"] - d * float(qn @ nf) - ym * float(qn @ e2)) / float(qn @ e1); Xl = nf * d + xq * e1 + ym * e2
            if ((n @ qn > 0.85) & (np.abs(c @ qn - q["d"]) < vt.BAND) & (np.linalg.norm(c - Xl, axis=1) < 0.6)).sum() < 50: continue
            if abs(xq - x0) < 0.08: x0 = xq; snapped += 1
            elif abs(xq - x1) < 0.08: x1 = xq; snapped += 1
        P = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    if 0.5 * abs(np.dot(P[:, 0], np.roll(P[:, 1], -1)) - np.dot(P[:, 1], np.roll(P[:, 0], -1))) < 0.3: continue
    sa = 0.5 * (np.dot(P[:, 0], np.roll(P[:, 1], -1)) - np.dot(P[:, 1], np.roll(P[:, 0], -1)))
    if sa < 0: P = P[::-1]
    bx0, by0 = P.min(0) - 0.1; bx1, by1 = P.max(0) + 0.1
    ch = dict(x0=bx0, y0=by0, nx=int(math.ceil((bx1 - bx0) / CELL)), ny=int(math.ceil((by1 - by0) / CELL)), own=(bx0, by0, 50.0, np.ones((1, 1), int), 1))
    R = np.zeros((ch["ny"], ch["nx"]), np.uint8); cv2.fillPoly(R, [np.round(np.c_[(P[:, 0] - bx0) / CELL - .5, (P[:, 1] - by0) / CELL - .5]).astype(np.int32)], 1); R = R > 0
    vt.classify(p, ch, scene, PLANES); clutter = float(ch["front"][R].mean())
    if clutter > (0.5 if b["hz"] else 0.08):                    # 누운 판은 물건이 올라가 있는 게 보통이라 절반까지, 서 있는 판은 8 % 까지 — 앞을 다른 면이 가로지르면(기둥 옆면이 앞면과 만나는 곳) 톱니 모양 경계가 생김
        skipped.append((b["area"], f"위에 · 앞에 놓인 것이 많음({clutter:.2f})")); continue
    ch["fillc"] = vt.fill_candidates(p, ch); views, thr, seen, agree = vt.view_pass(p, ch, cam, vids, depth_cache); vt.decide_fill(p, ch, thr, seen, agree); vt.clean_mask(ch)
    zone = ch["zone"] & R if b["hz"] else np.zeros(R.shape, bool)
    ch["sup"] = R & (np.abs(ch["tback"]) < 0.05); fm = np.zeros(R.shape, np.uint8); fm[R & ~ch["sup"]] = 2; ch["fmode"] = fm; ch["zone"] = zone
    vt.select_views(p, ch, cam, views, small)
    need = set(ch["views"]) | set(k for k, _ in ch["held"]); fr = vt.read_frames(cam["video"], [cam["row"][k] for k in need]); photos = {k: fr[int(cam["row"][k])] for k in need if int(cam["row"][k]) in fr}
    vt.bake(p, ch, cam, photos, small)
    info = dict(kind="panel", lying=bool(b["hz"]), snapped_edges=0 if b["hz"] else snapped, n=nf.tolist(), d=d, area=round(float(abs(sa)), 2), corners=len(P), fit=round(fit, 2), clutter=round(clutter, 2), tilt_deg=b["tilt_deg"], z=round(float(mu[2]), 2), photo_frac=round(ch["photo_frac"], 2),
                views=len(ch["views"]), score=ch["score"], rolled_back=bool(ch["rolled_back"]), holes=[], fill_photo_m2=0.0, fill_color_m2=round(float((fm == 2).sum() * CELL * CELL), 2), offplane_m2=round(ch.get("offplane_cells", 0) * CELL * CELL, 2), reverted_m2=round(ch.get("reverted_m2", 0.0), 2), center=np.round(mu, 2).tolist())
    if ch["rolled_back"] or ch["photo_frac"] < 0.5: skipped.append((b["area"], f"구운 결과가 조건 미달(되돌림 {ch['rolled_back']} · 사진 {ch['photo_frac']:.2f})")); continue
    cen = P.mean(0); XY = np.vstack([cen, P]); v = (nf * (d + OFF))[None] + XY[:, :1] * e1 + XY[:, 1:] * e2; k_ = len(P)
    f = np.array([[0, 1 + i, 1 + (i + 1) % k_] for i in range(k_)]); uv = np.c_[(XY[:, 0] - bx0) / (ch["nx"] * CELL), (XY[:, 1] - by0) / (ch["ny"] * CELL)]
    Rin = ndi.binary_erosion(R, iterations=1); cx, cy = np.floor((c @ e1 - bx0) / CELL).astype(int), np.floor((c @ e2 - by0) / CELL).astype(int); ok = (cx >= 0) & (cx < ch["nx"]) & (cy >= 0) & (cy < ch["ny"])
    inside = np.zeros(len(c), bool); inside[ok] = Rin[cy[ok], cx[ok]]; kill = inside & ((np.abs(off) < 0.012) | ((n @ nf > 0.5) & (np.abs(off) < 0.03))); drop |= kill; info["faces_removed"] = int(kill.sum())
    cv2.imwrite(os.path.join(out, f"sheet_{nsheet:03d}.jpg"), ch["tex"][:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90]); np.savez(os.path.join(out, f"sheet_{nsheet:03d}.npz"), v=v.astype(np.float32), f=f, uv=uv.astype(np.float32))
    res["sheets"].append(info); done.append(info); used.append((nf, d, mu.copy(), e1, e2, 0.5 * (P[:, 0].max() - P[:, 0].min()), 0.5 * (P[:, 1].max() - P[:, 1].min()))); nsheet += 1
    print("바꿈:", "누운 판" if b["hz"] else "서 있는 판", {k: info[k] for k in ("area", "corners", "snapped_edges", "fit", "clutter", "photo_frac", "views", "center")})
if not os.path.exists(os.path.join(out, "visual_drop_base.npy")): shutil.copy(os.path.join(src, "visual_drop_base.npy") if os.path.exists(drop0) else os.path.join(src, "visual_drop.npy"), os.path.join(out, "visual_drop_base.npy"))
np.save(os.path.join(out, "visual_drop.npy"), drop); res["panels"] = done; res["panels_skipped"] = [dict(area=a, why=w) for a, w in skipped]; res["panels_s"] = round(time.time() - t0, 1)
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
print("바꾼 판", len(done), "· 건너뜀", len(skipped), {w.split("(")[0]: sum(1 for _, x in skipped if x.split("(")[0] == w.split("(")[0]) for _, w in skipped}, "· 걸린 시간", res["panels_s"], "초")
