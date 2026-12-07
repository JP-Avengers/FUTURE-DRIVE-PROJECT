"""의자 다리를 '바닥 기준 움직임 차이'로 가려내 세우기 (사용자가 고른 ⓪ — AI 모델 없이).
python parallax_legs.py <작업> <vt 출력(바탕)> <새 출력> --chair=6 [--fig=<그림 폴더>] [--peek] [--dry]
생각: 카메라 자세와 바닥 평면(z = 바닥)을 알고 있으므로, 옆 사진을 "모든 것이 바닥에 붙어 있다"고 보고 이 사진 시점으로 옮겨 겹칠 수 있다.
 바닥에 붙은 것(타일 줄눈 · 케이블 · 얼룩)은 딱 겹쳐 지워지고, 바닥 위로 솟은 것(다리 · 바퀴 · 좌석)만 어긋나 남는다.
 앞 판(사진 윤곽 Canny · 막대 찾기)이 다리를 못 가려낸 주범이 바로 바닥 줄눈 · 케이블이었다(RESULT.md).
1) 사진마다 이웃 사진 둘(앞 · 뒤, 카메라가 12 ~ 35 cm 움직인 것)을 바닥 평면으로 옮겨 겹치고, 밝기 차이가 큰 화소 = '솟은 것' 지도. 둘 가운데 작은 쪽을 씀(한쪽만 다른 것은 가림 · 반짝임).
2) 의자 밑 공간의 1 cm 칸마다 여러 사진에 비춰, 보이는(앞이 안 막힌) 사진 가운데 '솟은 것' 위에 떨어지는 비율 = 표. 표 높고 여러 방향에서 본 칸만 남김.
3) 남은 칸에서 다리(좌석에서 바닥까지 이어진 가는 줄)를 뽑아 매끈한 곡선 하나(3차 베지어) + 의자마다 한 색의 관으로.
있던 메쉬는 지우지 않는다. 안 잡힌 다리를 지어내지 않는다. --peek: 1)의 지도를 사진 위에 겹친 그림만 그리고 멈춤."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views
from scipy import ndimage as ndi
from depth_legs import chair_frames, legs_from_slices, merge_legs, ZLO, ZTOP
from leg_votes import find_chairs, load_mesh, VW, VH
from leg_curve import fit_bez, bez, tube

HS = 0.5                         # 지도는 절반 크기에서
BMIN, BMAX, BTGT, TWIN = 0.12, 0.35, 0.22, 3.0   # 이웃 사진: 카메라가 움직인 거리(목표 22 cm) · 시간 창(초). 처음의 6 ~ 20 cm 로는 다리가 제 굵기만큼도 안 움직여 테두리만 남았다
THR = 16.0                       # 밝기 차이(0 ~ 255) 넘으면 '솟은 것'
VOX, SCORE, MINSEEN, SPREAD = 0.01, 0.55, 6, 30.0


def floor_warp(VS, i, j, zf, roi, img_j):
    """사진 j 를 바닥 평면 z = zf 로 사진 i 시점에 옮김 (roi 안, 절반 크기). → 옮긴 그림, 유효 칸"""
    x0, y0, x1, y1 = roi; us, vs = np.meshgrid(np.arange(x0, x1, 1 / HS), np.arange(y0, y1, 1 / HS)); T = VS["T"][i]; fx, fy, cx, cy = VS["K"][i]
    d = np.stack([(us - cx) / fx, (vs - cy) / fy, np.ones_like(us)], -1) @ T[:3, :3].T; o = T[:3, 3]; tt = (zf - o[2]) / d[..., 2]; ok = tt > 0
    P = o + tt[..., None] * d; u, v, z = views.project(VS, j, P.reshape(-1, 3)); u, v = u.reshape(us.shape), v.reshape(us.shape); ok &= (z.reshape(us.shape) > 0.2) & (u >= 0) & (v >= 0) & (u < VW - 1) & (v < VH - 1)
    w = cv2.remap(img_j, u.astype(np.float32), v.astype(np.float32), cv2.INTER_LINEAR); return w, ok


def prep(img):
    g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY).astype(np.float32), (0, 0), 1.5); return g


def raised_map(VS, i, nbrs, zf, roi, grays):
    """→ (솟은 것 지도, 차이, 쓸 만한가). 바닥으로 옮긴 뒤 사진끼리 한 번 더 미세하게 맞춤(ECC 호모그래피 — ROI 의 대부분인 바닥이 맞춰지고 다리는 튀는 것으로 남음):
    자세가 몇 cm 어긋난 사진은 옮겨도 바닥이 안 겹쳐 바닥 전체가 '솟은 것'이 됐다(처음 판의 6장 중 3장). 맞춘 뒤에도 ROI 의 35 % 넘게가 '솟은 것'이면 그 사진은 안 씀."""
    x0, y0, x1, y1 = roi; gi = cv2.resize(grays[i][y0:y1, x0:x1], None, fx=HS, fy=HS, interpolation=cv2.INTER_AREA); D = []
    for j in nbrs:
        w, ok = floor_warp(VS, i, j, zf, roi, grays[j]); w = w[:gi.shape[0], :gi.shape[1]]; ok = ok[:gi.shape[0], :gi.shape[1]]
        if ok.mean() < 0.5: continue
        w = w * (np.median(gi[ok]) / max(np.median(w[ok]), 1e-3))
        try:
            Wm = np.eye(3, dtype=np.float32); _, Wm = cv2.findTransformECC(gi, w, Wm, cv2.MOTION_HOMOGRAPHY, (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 60, 1e-4), ok.astype(np.uint8), 5)
            w = cv2.warpPerspective(w, Wm, (gi.shape[1], gi.shape[0]), flags=cv2.INTER_LINEAR + cv2.WARP_INVERSE_MAP); ok = cv2.warpPerspective(ok.astype(np.uint8), Wm, (gi.shape[1], gi.shape[0]), flags=cv2.INTER_NEAREST + cv2.WARP_INVERSE_MAP) > 0
        except cv2.error: pass
        d = np.abs(gi - w); d[~ok] = np.nan; D.append(d)
    if not D: return None, None, False
    with np.errstate(all="ignore"): d = np.nanmin(np.stack(D), 0) if len(D) > 1 else D[0]
    m = np.nan_to_num(d, nan=0.0) > THR; m = ndi.binary_opening(m, iterations=1); frac = float(m[np.isfinite(d)].mean()) if np.isfinite(d).any() else 1.0
    return m, d, frac < 0.35


def neighbours(VS, i, pool):
    o = VS["T"][i][:3, 3]; t = VS["t"][i]; bef, aft = [], []
    for j in pool:
        if j == i or abs(VS["t"][j] - t) > TWIN: continue
        b = np.linalg.norm(VS["T"][j][:3, 3] - o)
        if BMIN <= b <= BMAX: (bef if j < i else aft).append((abs(b - BTGT), j))
    return [min(x)[1] for x in (bef, aft) if x]


if __name__ == "__main__":
    os.environ.pop("S2S_FRAME_SHIFT", None)
    a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
    want = [int(x) for x in opt("chair", "6").split(",") if x]; fig = opt("fig", None); t0 = time.time()
    SCORE, MINSEEN = float(opt("score", SCORE)), int(opt("minseen", MINSEEN))
    M = load_mesh(job, src); zf = M["zf"]; cam = vtc.cameras(job); VS = views.load(job, cam); chairs = [c for c in find_chairs(M) if c["id"] in want]; ev, ef, ec, base, made = [], [], [], 0, []
    for ch in chairs:
        passes = chair_frames(VS, ch, every=1); pool = sorted(i for p in passes for i in p); tgt = pool[:: max(len(pool) // 70, 1)]
        need = sorted(set(tgt) | {j for i in tgt for j in neighbours(VS, i, pool)}); imgs = vtc.read_frames_exact(VS["video"], [k + views.VSHIFT for k in need])
        grays = {k: prep(imgs[k + views.VSHIFT]) for k in need if k + views.VSHIFT in imgs}
        lo = np.array(ch["box_min"]); hi = np.array(ch["box_max"]); lo[2] = zf + ZLO; hi[2] = zf + ch["seat_z"] - ZTOP; box = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        maps = {}
        for i in tgt:
            if i not in grays: continue
            nb = [j for j in neighbours(VS, i, pool) if j in grays]
            if not nb: continue
            u, v, z = views.project(VS, i, box)
            if (z < 0.2).any(): continue
            roi = (int(max(u.min() - 20, 0)), int(max(v.min() - 20, 0)), int(min(u.max() + 20, VW)), int(min(v.max() + 20, VH)))
            if roi[2] - roi[0] < 60 or roi[3] - roi[1] < 60: continue
            m, d, good = raised_map(VS, i, nb, zf, roi, grays)
            if good: maps[i] = (roi, m, d)
            else: nbad = locals().get('nbad', 0) + 1
        print(f"  의자 #{ch['id']}: 사진 {len(maps)}장에 '솟은 것' 지도 · 바닥이 안 겹쳐 뺀 사진 {locals().get('nbad', 0)}장 ({time.time() - t0:.0f}초)")
        if fig:
            os.makedirs(fig, exist_ok=True); ks = list(maps)[:: max(len(maps) // 6, 1)][:6]; tiles = []
            for k in ks:
                roi, m, d = maps[k]; x0, y0, x1, y1 = roi; im = cv2.resize(imgs[k + views.VSHIFT][y0:y1, x0:x1], (m.shape[1], m.shape[0]), interpolation=cv2.INTER_AREA); ov = im.copy(); ov[m] = (0.4 * ov[m] + 0.6 * np.array([255, 0, 255])).astype(np.uint8)
                t_ = np.hstack([im, np.full((im.shape[0], 4, 3), 255, np.uint8), ov]); s = 360 / t_.shape[0]; tiles.append(cv2.resize(t_, None, fx=s, fy=s))
            W = max(t_.shape[1] for t_ in tiles); tiles = [np.hstack([t_, np.full((t_.shape[0], W - t_.shape[1], 3), 255, np.uint8)]) for t_ in tiles]
            from PIL import Image, ImageDraw, ImageFont
            body = np.vstack([np.hstack(tiles[q:q + 2]) if q + 1 < len(tiles) else np.hstack([tiles[q], np.full_like(tiles[q], 255)]) for q in range(0, len(tiles), 2)]); hd = Image.new("RGB", (body.shape[1], 44), (20, 20, 20))
            ImageDraw.Draw(hd).text((10, 8), "⓪ 바닥 기준 움직임 차이 · 왼쪽 = 실제 사진, 오른쪽 = 분홍: 바닥 위로 솟아 남은 것(바닥 줄눈 · 케이블은 지워져야 함)", font=ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", 22), fill=(255, 255, 255))
            Image.fromarray(np.vstack([np.asarray(hd), body])).save(os.path.join(fig, f"chair{ch['id']}_raised.jpg"), quality=90)
        if "--peek" in sys.argv: continue
        # 2) 투표
        shape = np.ceil((hi - lo) / VOX).astype(int); I = np.indices(shape).reshape(3, -1).T; P = lo + (I + 0.5) * VOX; hit = np.zeros(len(P)); seen = np.zeros(len(P)); dirs = [[] for _ in range(1)]; az = np.zeros((len(P), 8))
        for i, (roi, m, d) in maps.items():
            u, v, z = views.project(VS, i, P); x0, y0, x1, y1 = roi; mu, mv = ((u - x0) * HS).astype(int), ((v - y0) * HS).astype(int); ok = (z > 0.2) & (mu >= 0) & (mv >= 0) & (mu < m.shape[1]) & (mv < m.shape[0])
            D = vtc.read_depth(VS["depth"].format(i)); s = D.shape[1] / VW; du, dv = np.clip((u * s).astype(int), 0, D.shape[1] - 1), np.clip((v * s).astype(int), 0, D.shape[0] - 1)
            ok &= ~((D[dv, du] > 0) & (D[dv, du] < z - 0.06)); dn = np.isfinite(d[np.clip(mv, 0, m.shape[0] - 1), np.clip(mu, 0, m.shape[1] - 1)]); ok &= dn
            seen[ok] += 1; hit[ok] += m[mv[ok], mu[ok]]; o = VS["T"][i][:3, 3]; b = (np.degrees(np.arctan2(o[1] - P[ok, 1], o[0] - P[ok, 0])) % 360 // 45).astype(int); az[np.flatnonzero(ok), b] = 1
        sc = hit / np.maximum(seen, 1); spread = az.sum(1) * 45
        if fig: np.savez(os.path.join(fig, f"chair{ch['id']}_votes.npz"), P=P, sc=sc, seen=seen, spread=spread)
        keep = (sc >= SCORE) & (seen >= MINSEEN) & (spread >= SPREAD + 15); keep = keep.reshape(shape)
        cnt = (sc * 10).astype(np.int32); raw = legs_from_slices(keep, lo, zf, ch); legs = merge_legs(raw, keep, cnt, lo) if raw else []
        print(f"  남은 칸 {int(keep.sum())} → 줄 {len(raw)} → 다리 {len(legs)}개")
        if fig: np.savez(os.path.join(fig, f"chair{ch['id']}_parallax.npz"), keep_pts=lo + (np.argwhere(keep) + 0.5) * VOX, lines=np.vstack([np.c_[L["line"], np.full(len(L["line"]), j)] for j, L in enumerate(legs)]) if legs else np.zeros((0, 4)))
        for L in legs:
            line = L["line"]
            if len(line) < 5: continue
            C = fit_bez(line); ln = bez(C, np.linspace(0, 1, 40)); r = float(np.clip(L["r"], 0.007, 0.014)); base = tube(ln, r, np.array([0.475, 0.478, 0.471]), ev, ef, ec, base)
            made.append(dict(chair=ch["id"], center=np.round(ln.mean(0), 3).tolist(), normal=[1.0, 0.0, 0.0], zspan_cm=round(100 * float(np.ptp(ln[:, 2])), 1), radius_cm=round(100 * r, 2)))
    print(f"다리 {len(made)}개 · {time.time() - t0:.0f}초")
    if "--dry" in sys.argv or "--peek" in sys.argv: sys.exit()
    if os.path.isdir(out): shutil.rmtree(out)
    shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
    if ev: np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32))
    res["parallax_legs"] = made; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
