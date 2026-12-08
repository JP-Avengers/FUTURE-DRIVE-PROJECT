"""영상 프레임 몇 장으로 판에 사진 굽기 — 천장(평면을 바닥 범위까지 늘림) · 책상 옆판 · 가림판.
python vt_photobake.py <작업> <vt 출력(바탕)> <새 출력> [--px=0.01] [--nf=6] [--no-ceiling] [--no-panels]
사용자: "판떼기가 너무 인위적 · 단색 · 질감이 없다" → 원인 = 그 판들은 엔진 메쉬 색(수백 장 평균이라 뭉개짐)이나 한 색으로 칠했음.
"기존에 있는 고해상도 영상의 프레임 몇 장으로 사진을 구우면 안 되나" → 이 단계.
 굽기(판 하나 = 직사각형, 가로 u · 세로 v 축): 판 가운데를 정면에 가깝게 · 가까이 · 선명하게 본 키프레임을 점수로 골라 nf 장. 텍셀(px)마다 그 프레임들에 비춰
   보이는지(화면 안 · 그 프레임의 LiDAR 깊이가 텍셀보다 4 cm 넘게 앞이면 가림) · 무게(정면도² / 거리² × 선명도) → 무게가 그 텍셀 최고의 절반 넘는 프레임만 섞음(가장 좋은 몇 장만 → 안 뭉개짐).
   밝기 · 색 배율은 쓰는 사진 모두를 한꺼번에 풂(겹쳐 본 텍셀의 로그 비율). 천장은 무게를 칸 단위로 흐려 경계 없이 섞고, 판은 3장 넘게 본 텍셀의 가운데값(케이블 빼기). 어느 프레임에도 안 보인 텍셀은 둘레 색으로 채움(cv2.inpaint).
 천장: 위를 보는(아래를 향한) 판 가운데 가장 넓은 층의 높이 · 바닥 판이 덮은 범위(2 cm 칸으로 그려 구멍 메움) − 다른 천장 층 → 그 범위 전체에 판을 세우고 굽기.
   같은 층의 원래 천장 판은 비우고 새 판 하나로 통째로 바꿈(겹쳐 두면 두 판이 몇 mm 어긋나 조명 둘레에 이음매 · 두 겹 테두리가 보였다). 그 범위의 천장 12 cm 안 울퉁불퉁한 원래 면은 지움(12 cm 넘게 내려온 프로젝터 · 에어컨은 남김).
 책상 옆판 · 가림판: result.json 의 desk_panels · partitions 자리에서 양쪽 큰 면에 2 mm 앞으로 사진 판을 덧댐(스캔 색 판 위를 덮음).
결과: 새 판은 sheet_NNN.npz(v · f · uv) + .jpg, result.json["photobake"]."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes"))
import numpy as np, cv2, vtc, vt, views
from scipy import ndimage as ndi
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
PX, NF = float(opt("px", 0.01)), int(opt("nf", 6)); t0 = time.time(); up = np.array([0, 0, 1.0])
cam = vtc.cameras(job); rows = np.asarray(cam["row"]).astype(int); T = cam["T"]; KW = cam["K"]; s16 = 1920.0 / KW[0]; FX, FY, CX, CY = (np.array(KW[2:]) * s16)
G = vtc.read_prims(vtc.usd_path(job)); res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); drop = np.load(os.path.join(src, "visual_drop.npy"))
fl = [s for s in res["sheets"] if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]; zf = float(fl[0]["d"]) if fl else float(np.percentile(G["Visual"][0][:, 2], 1))
CP = T[:, :3, 3]; FW = T[:, :3, 2]


def rect_points(o, u, v, W, H):
    nu, nv = max(int(np.ceil(W / PX)), 2), max(int(np.ceil(H / PX)), 2); su, sv = W / nu, H / nv
    ii, jj = np.meshgrid(np.arange(nu), np.arange(nv)); P = o + u * ((ii + 0.5) * su)[..., None] + v * ((nv - 1 - jj + 0.5) * sv)[..., None]       # 그림 줄 0 = 위(v 큰 쪽)
    return P, nu, nv


def choose(center, n, k=NF, dmax=5.0):
    d = center - CP; L = np.linalg.norm(d, axis=1); cosv = np.maximum(-(d @ n) / np.maximum(L, 1e-6), 0); look = (d * FW).sum(1) / np.maximum(L, 1e-6)
    sc = cosv ** 2 * np.clip(look, 0, 1) ** 2 / np.maximum(L, 0.5) ** 2 * (L < dmax); order = np.argsort(-sc); pick = []
    for j in order:
        if sc[j] <= 0: break
        if all(abs(int(rows[j]) - int(rows[q])) > 40 for q in pick): pick.append(int(j))
        if len(pick) >= k: break
    return pick


SHARP = {}
MODE = {"blend": "median"}
def sharp(img):
    g = cv2.cvtColor(cv2.resize(img, (480, 360)), cv2.COLOR_RGB2GRAY); return float(cv2.Laplacian(g, cv2.CV_32F).var())


def bake(P, n, picks, frames, mask=None):
    """P (nv, nu, 3) 텍셀 자리 → (그림 uint8 RGB, 본 비율)"""
    nv, nu = P.shape[:2]; Q = P.reshape(-1, 3); acc = []; ws = []
    for j in picks:
        r = int(rows[j]); img = frames.get(r + views.VSHIFT)
        if img is None: continue
        R = T[j][:3, :3]; X = (Q - T[j][:3, 3]) @ R; z = X[:, 2]; ok = z > 0.2; u = np.full(len(Q), -1.0); v = np.full(len(Q), -1.0)
        u[ok] = FX * X[ok, 0] / z[ok] + CX; v[ok] = FY * X[ok, 1] / z[ok] + CY; ok &= (u > 2) & (v > 2) & (u < 1917) & (v < 1437)
        D = vtc.read_depth(cam["depth"][j]); sd = D.shape[1] / 1920.0; du, dv = np.clip((u * sd).astype(int), 0, D.shape[1] - 1), np.clip((v * sd).astype(int), 0, D.shape[0] - 1)
        dd = D[dv, du]; ok &= ~((dd > 0.2) & (dd < z - 0.04))                                          # 앞이 막힘
        if mask is not None: ok &= mask.ravel()
        if ok.sum() < 50: continue
        dvec = Q - T[j][:3, 3]; L = np.linalg.norm(dvec, axis=1); cosv = np.maximum(-(dvec @ n) / np.maximum(L, 1e-6), 0.05)
        edge = np.minimum.reduce([u, v, 1919 - u, 1439 - v]) / 120.0; w = cosv ** 2 / np.maximum(L, 0.5) ** 2 * np.clip(edge, 0.1, 1) * SHARP.get(r, 1.0); w[~ok] = 0
        col = np.zeros((len(Q), 3), np.float32); io = np.flatnonzero(ok)
        for c0 in range(0, len(io), 30000):                                                             # cv2.remap 은 한 번에 32,767 줄까지
            ic = io[c0:c0 + 30000]; col[ic] = cv2.remap(img, u[ic].astype(np.float32)[:, None], v[ic].astype(np.float32)[:, None], cv2.INTER_LINEAR)[:, 0].astype(np.float32)
        acc.append(col); ws.append(w)
    if not acc: return None, 0.0
    A, Wt = np.stack(acc), np.stack(ws); K = len(A)
    # 밝기 · 색 배율을 한꺼번에(색 채널마다, 로그): 두 사진이 같이 본 텍셀의 로그 비율 가운데값 r_ij 를 모아 g_i − g_j = r_ij 를 최소제곱, 배율의 평균은 1
    #   (처음에는 '가장 좋은 사진' 하나에만 맞춰, 자리마다 쓰는 사진이 바뀌면 밝기가 튀었다 — 사용자: "색상이나 밝기가 튀는데")
    lum_ok = (A.mean(2) > 25) & (A.mean(2) < 235); rows_, rhs = [], []
    for i in range(K):
        for j in range(i + 1, K):
            m = (Wt[i] > 0) & (Wt[j] > 0) & lum_ok[i] & lum_ok[j]
            if m.sum() < 200: continue
            r = np.median(np.log(A[i][m] + 1) - np.log(A[j][m] + 1), 0); row = np.zeros(K); row[i], row[j] = 1, -1; rows_.append(row); rhs.append(r)
    if rows_:
        M_ = np.vstack(rows_ + [np.ones(K) * 0.1]); R_ = np.vstack(rhs + [np.zeros(3)]); g = np.linalg.lstsq(M_, R_, rcond=None)[0]; A = A * np.exp(-g)[:, None, :]
    if MODE["blend"] == "median":                                                                       # 판: 3장 넘게 본 텍셀은 가운데값(판 앞 케이블이 빠지게)
        wmax = Wt.max(0); keep = Wt >= 0.5 * wmax[None]; Wk = Wt * keep; s = Wk.sum(0); out = (A * Wk[..., None]).sum(0) / np.maximum(s, 1e-9)[:, None]
        km = Wt >= 0.2 * wmax[None]; nk = km.sum(0); B = np.where(km[..., None], A, np.nan)
        if (nk >= 3).any(): out[nk >= 3] = np.nanmedian(B[:, nk >= 3], axis=0)
    else:                                                                                               # 천장: 무게를 칸 단위로 흐려 사진이 바뀌는 자리를 서서히(경계 없음), 좋은 사진 쪽으로 기울게 무게²
        Wg = np.stack([cv2.GaussianBlur((w ** 2).reshape(nv, nu).astype(np.float32), (0, 0), 6).ravel() * (w > 0) for w in Wt]); s = Wg.sum(0); out = (A * Wg[..., None]).sum(0) / np.maximum(s, 1e-12)[:, None]
    seen = s > 0; img = np.clip(out, 0, 255).astype(np.uint8).reshape(nv, nu, 3); hole = (~seen).reshape(nv, nu).astype(np.uint8)
    cover = float(seen[mask.ravel()].mean()) if mask is not None and mask.any() else float(seen.mean())          # 천장: 범위 안에서만 셈(긴 복도는 네모 상자의 대부분이 범위 밖이라 7 % 로 나와 건너뛰었다)
    if hole.any() and seen.any(): img = cv2.inpaint(img, hole, 5, cv2.INPAINT_TELEA)
    return img, cover


def save_sheet(o, u, v, W, H, img, nrm, kind, info):
    k = len(glob.glob(os.path.join(out, "sheet_*.npz"))); V = np.array([o, o + u * W, o + u * W + v * H, o + v * H], np.float32); uv = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.float32)
    f = np.array([[0, 1, 2], [0, 2, 3]]) if np.dot(np.cross(u, v), nrm) > 0 else np.array([[0, 2, 1], [0, 3, 2]])
    np.savez(os.path.join(out, f"sheet_{k:03d}.npz"), v=V, f=f, uv=uv); cv2.imwrite(os.path.join(out, f"sheet_{k:03d}.jpg"), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])
    res["sheets"].append(dict(kind=kind, n=np.round(nrm, 4).tolist(), d=float(np.dot(nrm, o)), area=round(float(W * H), 3), **info))


# ---- 할 일 모으기 ----
jobs = []                                                                                               # (이름, o, u, v, W, H, n, 마스크 또는 None, kind, info)
if "--no-ceiling" not in sys.argv:
    ce = [(i, s) for i, s in enumerate(res["sheets"]) if s.get("kind") == "horiz" and s["n"][2] < -0.9]
    if ce:
        def ras(idx, x0, y0, nx, ny):
            m = np.zeros((ny, nx), np.uint8)
            for i in idx:
                d = np.load(os.path.join(src, f"sheet_{i:03d}.npz")); V = d["v"]
                for f in d["f"]: cv2.fillPoly(m, [np.round((V[f, :2] - [x0, y0]) / 0.02).astype(np.int32)], 1)
            return m > 0
        main = max(ce, key=lambda t: t[1].get("area", 0)); zc = -float(main[1]["d"]); FS = [i for i, s in enumerate(res["sheets"]) if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]
        allv = np.vstack([np.load(os.path.join(src, f"sheet_{i:03d}.npz"))["v"] for i in FS + [c[0] for c in ce]]); x0, y0 = allv[:, :2].min(0) - 0.1; nx, ny = (np.ceil((allv[:, :2].max(0) + 0.1 - [x0, y0]) / 0.02)).astype(int) + 1
        foot = ndi.binary_fill_holes(ndi.binary_closing(ras(FS, x0, y0, nx, ny), iterations=10)); others = ndi.binary_dilation(ras([c[0] for c in ce if abs(-c[1]["d"] - zc) > 0.05], x0, y0, nx, ny), iterations=5)
        samel = ras([c[0] for c in ce if abs(-c[1]["d"] - zc) <= 0.05], x0, y0, nx, ny)                                   # 같은 층 원래 천장 판이 덮던 곳도(바닥 판은 가구 밑에서 비어, 그 위 천장이 빠져 회색 배경막이 보였다)
        foot = ndi.binary_fill_holes(ndi.binary_closing(foot | samel, iterations=25)); fill = foot & ~others; yy, xx = np.nonzero(fill)
        if len(yy):
            bx0, by0, bx1, by1 = x0 + xx.min() * 0.02, y0 + yy.min() * 0.02, x0 + (xx.max() + 1) * 0.02, y0 + (yy.max() + 1) * 0.02; W, H = bx1 - bx0, by1 - by0
            px_c = max(PX, max(W, H) / 4096)                                                            # 큰 복도는 칸을 키워 그림이 4096 을 넘지 않게
            zs = zc - vt.OFF;                                                                       # 원래 천장 판 자리(같은 층의 원래 판은 아래에서 비움 — 겹치면 몇 mm 어긋난 이음매가 보였다)
            same = [c[0] for c in ce if abs(-c[1]["d"] - zc) <= 0.05]; o = np.array([bx0, by1, zs]); u = np.array([1.0, 0, 0]); v = np.array([0, -1.0, 0])     # 아래에서 볼 때 바르게: u = x, v = −y
            jobs.append(("천장", o, u, v, W, H, np.array([0, 0, -1.0]), (fill, x0, y0, bx0, by1), "photobake_ceiling", dict(z=round(zc, 3), px=round(px_c, 4), replaced=same)))
if "--no-panels" not in sys.argv:
    for p in res.get("desk_panels", []):
        n = np.array(p["normal"], float); c = np.array(p["center"], float); t = np.cross(up, n); t /= np.linalg.norm(t); hw = p["width"] / 2; z0, z1 = zf + p["z0"], zf + p["z1"]; th = p.get("thick_cm", 2.0) / 200 + 0.002
        for sg in (1, -1): jobs.append(("책상 옆판", np.r_[c[:2], 0] + n * sg * th - t * hw * sg + up * z0, t * sg, up, 2 * hw, z1 - z0, n * sg, None, "photobake_panel", dict(src="desk_panel")))
    for p in res.get("partitions", []):
        n = np.array(p["normal"], float); c = np.array(p["center"], float); t = np.cross(up, n); t /= np.linalg.norm(t); hw = p["width"] / 2; zt = c[2] - p["height"] / 2; th = p.get("thick_cm", 3.0) / 200 + 0.002
        for sg in (1, -1): jobs.append(("가림판", np.r_[c[:2], 0] + n * sg * th - t * hw * sg + up * zt, t * sg, up, 2 * hw, p["height"], n * sg, None, "photobake_panel", dict(src="partition")))
print(f"굽을 판 {len(jobs)}장 (천장 {sum(j[0] == '천장' for j in jobs)} · 책상 옆판 {sum(j[0] == '책상 옆판' for j in jobs)} · 가림판 {sum(j[0] == '가림판' for j in jobs)})", flush=True)

# ---- 프레임 고르기 · 한꺼번에 꺼내기 ----
plan = []
for jb in jobs:
    name, o, u, v, W, H, n, mk, kind, info = jb
    if name == "천장":                                                                                  # 넓은 천장: 범위를 3 m 칸으로 나눠 칸마다 프레임을 고름
        fillm, x0, y0, bx0, by1 = mk; pk = set()
        for gx in np.arange(bx0 + 1.5, bx0 + W, 3.0):
            for gy in np.arange(by1 - H + 1.5, by1, 3.0):
                ix, iy = int((gx - x0) / 0.02), int((gy - y0) / 0.02)
                if 0 <= iy < fillm.shape[0] and 0 <= ix < fillm.shape[1] and fillm[max(iy - 50, 0):iy + 50, max(ix - 50, 0):ix + 50].any(): pk |= set(choose(np.array([gx, gy, o[2]]), n, k=4, dmax=6.0))
        plan.append(sorted(pk))
    else: plan.append(choose(o + u * W / 2 + v * H / 2, n))
need = sorted({int(rows[j]) + views.VSHIFT for p in plan for j in p}); frames = vt.read_frames(cam["video"], need) if need else {}
for r, img in frames.items(): SHARP[r - views.VSHIFT] = sharp(img)
if SHARP: med = np.median(list(SHARP.values())); SHARP.update({k: float(np.clip(v_ / med, 0.3, 2.0)) for k, v_ in SHARP.items()})
print(f"프레임 {len(frames)}장 꺼냄 ({time.time() - t0:.0f}초)", flush=True)

# ---- 굽기 ----
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); stat = []; kill = np.zeros(len(drop), bool)
for jb, picks in zip(jobs, plan):
    name, o, u, v, W, H, n, mk, kind, info = jb; PXs = PX
    if name == "천장": PXs = info["px"]
    globals()["PX"] = PXs; P, nu, nv = rect_points(o, u, v, W, H); globals()["PX"] = float(opt("px", 0.01)); mask = None
    if name == "천장":
        fillm, x0, y0, bx0, by1 = mk; ix = np.clip(((P[..., 0] - x0) / 0.02).astype(int), 0, fillm.shape[1] - 1); iy = np.clip(((P[..., 1] - y0) / 0.02).astype(int), 0, fillm.shape[0] - 1); mask = fillm[iy, ix]
    MODE["blend"] = "smooth" if name == "천장" else "median"; img, cov = bake(P, n, picks, frames, mask)
    if img is None or cov < 0.2: stat.append(dict(name=name, frames=len(picks), coverage=round(cov, 2), skipped=True)); continue
    if name == "천장":                                                                                  # 범위 밖은 투명 대신 지움: 범위 안 텍셀로만 이루어진 삼각형 격자로 판을 만듦
        k = len(glob.glob(os.path.join(out, "sheet_*.npz"))); jj, ii = np.nonzero(mask); vid = -np.ones((nv + 1, nu + 1), int); cells = np.c_[jj, ii]; Vs, Fs, UV = [], [], []
        for (j_, i_) in cells:
            for dj, di in ((0, 0), (0, 1), (1, 1), (1, 0)):
                if vid[j_ + dj, i_ + di] < 0: vid[j_ + dj, i_ + di] = len(Vs); Vs.append(o + u * ((i_ + di) * W / nu) + v * ((nv - j_ - dj) * H / nv)); UV.append([(i_ + di) / nu, (nv - j_ - dj) / nv])
            a_, b_, c_, d_ = vid[j_, i_], vid[j_, i_ + 1], vid[j_ + 1, i_ + 1], vid[j_ + 1, i_]; Fs += [[a_, b_, c_], [a_, c_, d_]] if np.dot(np.cross(u, v), n) > 0 else [[a_, c_, b_], [a_, d_, c_]]
        np.savez(os.path.join(out, f"sheet_{k:03d}.npz"), v=np.array(Vs, np.float32), f=np.array(Fs, np.int64), uv=np.array(UV, np.float32)); cv2.imwrite(os.path.join(out, f"sheet_{k:03d}.jpg"), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])
        res["sheets"].append(dict(kind=kind, n=[0, 0, -1.0], d=-float(o[2]), area=round(float(mask.mean() * W * H), 2), **info))
        for i in info.get("replaced", []):                                                              # 같은 층의 원래 천장 판 비우기(번호는 그대로 둠)
            np.savez(os.path.join(out, f"sheet_{i:03d}.npz"), v=np.zeros((0, 3), np.float32), f=np.zeros((0, 3), np.int64), uv=np.zeros((0, 2), np.float32)); res["sheets"][i]["replaced_by_photobake"] = True
        V_, F_ = G["Visual"][0], G["Visual"][1]; c3 = V_[F_].mean(1); fillm, x0, y0 = mk[:3]; ixx = ((c3[:, 0] - x0) / 0.02).astype(int); iyy = ((c3[:, 1] - y0) / 0.02).astype(int); inr = (ixx >= 0) & (iyy >= 0) & (ixx < fillm.shape[1]) & (iyy < fillm.shape[0])
        hit = np.zeros(len(c3), bool); hit[inr] = fillm[iyy[inr], ixx[inr]]; zc_ = info["z"]; kill |= hit & (c3[:, 2] > zc_ - 0.12) & (c3[:, 2] < zc_ + 0.15)                     # 천장 12 cm 안의 울퉁불퉁한 원래 면
    else: save_sheet(o, u, v, W, H, img, n, kind, info)
    stat.append(dict(name=name, frames=len(picks), coverage=round(cov, 2), size_m=[round(W, 2), round(H, 2)], px_cm=round(100 * PXs, 1)))
np.save(os.path.join(out, "visual_drop.npy"), drop | kill); res["photobake"] = dict(items=stat, faces_removed=int(kill.sum()), s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
print(f"구운 판 {sum(not s_.get('skipped') for s_ in stat)}장 · 건너뜀 {sum(bool(s_.get('skipped')) for s_ in stat)} · 천장 울퉁불퉁 면 지움 {int(kill.sum())} · {time.time() - t0:.0f}초"); [print("  ", s_) for s_ in stat if s_["name"] == "천장" or s_.get("skipped")]
