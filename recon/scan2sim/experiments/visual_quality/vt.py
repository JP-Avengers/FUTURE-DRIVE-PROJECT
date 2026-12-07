"""시험 (저장소 밖): ① 배경막 Backdrop ② 평평한 면 + 사진 텍스쳐 Sheets. 묶음 USD 의 보이는 부분만 다룸.
python vt.py <작업 폴더> <출력 폴더> [--only-backdrop]
"""
import os, sys, json, time, math, heapq, csv
import numpy as np, cv2
from scipy import ndimage as ndi
import vtc

CELL = 0.02          # 칸 (m) — 면 위 판정 · 사진 고르기
TPC = 4              # 칸 하나의 텍셀 수 → 텍셀 5 mm
BAND = float(os.environ.get("S2S_BAND", "0.025"))         # 면에서 이만큼 안이면 그 면의 일부 (자세가 많이 흔들린 촬영은 평평한 면도 이보다 더 휘어 있다 — 시험용으로 바꿀 수 있음)
OFF = 0.010          # 판을 면 앞으로 내는 거리
MAX_VIEW_D = 4.5
T = {}
def tic(k, t0): T[k] = T.get(k, 0) + time.time() - t0


# ───────────────────────── 면 찾기
def face_data(v, f):
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    n = np.cross(b - a, c - a); ar = np.linalg.norm(n, axis=1) / 2
    return (a + b + c) / 3, n / (2 * ar[:, None] + 1e-12), ar

def peaks(off, w, min_area, binw=0.02, sep=0.06):
    if len(off) == 0: return []
    lo = off.min() - 0.1; nb = int((off.max() - lo) / binw) + 8
    h = np.bincount(((off - lo) / binw).astype(int), weights=w, minlength=nb)
    hs = np.convolve(h, np.ones(3), "same"); k = int(round(sep / binw)); out = []; taken = np.zeros(nb, bool)
    for i in np.argsort(-hs):
        if hs[i] < min_area: break
        if taken[max(0, i - k):i + k + 1].any(): continue
        taken[i] = True; s = slice(max(0, i - 1), i + 2)
        out.append((float((h[s] * (lo + (np.arange(nb)[s] + .5) * binw)).sum() / h[s].sum()), float(hs[i])))
    return out

def find_planes(c, n, ar, log):
    """맨해튼 가정: 위·아래 면과, 가장 흔한 수평 방향 둘의 수직 면 → [dict(n, d, kind)]  (면: n·x = d, n 은 방 안쪽)"""
    vert = np.abs(n[:, 2]) < 0.15
    ang = np.mod(np.arctan2(n[vert, 1], n[vert, 0]), np.pi / 2)
    h = np.bincount((ang / (np.pi / 2) * 180).astype(int) % 180, weights=ar[vert], minlength=180)
    hs = np.convolve(np.r_[h[-3:], h, h[:3]], np.ones(7), "valid"); th = (np.argmax(hs) + .5) / 180 * (np.pi / 2)
    d = np.mod(ang - th + np.pi / 4, np.pi / 2) - np.pi / 4; m = np.abs(d) < np.radians(4)
    th += float((d[m] * ar[vert][m]).sum() / ar[vert][m].sum())
    share = ar[vert][np.abs(np.mod(ang - th + np.pi / 4, np.pi / 2) - np.pi / 4) < np.radians(6)].sum() / ar[vert].sum()
    log(f"   벽 방향 {math.degrees(th):.1f}° — 수직 면의 {100 * share:.0f}% 가 이 두 방향")
    u, w, z = np.array([math.cos(th), math.sin(th), 0]), np.array([-math.sin(th), math.cos(th), 0]), np.array([0, 0, 1.0])
    P = []
    for a, kind, mina in ((u, "wall", 1.0), (w, "wall", 1.0), (z, "horiz", 1.5)):
        for s in (1, -1):
            sel = n @ (s * a) > 0.9
            for dd, area in peaks(c[sel] @ (s * a), ar[sel], mina):
                P.append(dict(n=s * a, d=dd, kind=kind, area=area, u=u))
    if os.environ.get("S2S_LOCAL_PLANES", "0") != "0":
        # 조각 벽: 위의 봉우리는 방 전체에서 넓은 평면만 잡는다. 복도처럼 벽이 문 · 기둥 · 벽감으로 2 m 마다 10 ~ 25 cm 씩 들락날락하면 벽의 24 % 만 판이 된다(잰 값).
        # → 벽을 따라 3 m 창(1.5 m 씩 옮김)마다 따로 봉우리를 찾아, 이미 있는 평면에서 3 cm 넘게 떨어진 것을 더함. 평면은 여전히 두 벽 방향 그대로(기울이지 않음)이고, 어느 조각에 쓰일지는 chunks 가 정함.
        nloc = 0; TILT = os.environ.get("S2S_LOCAL_PLANES", "0") == "2"       # 2: 조각마다 방향도 4도까지 맞춤 (한 번에 길게 찍은 복도는 벽이 조금씩 틀어져 있음 — 1도면 3 m 에 5 cm)
        for a, b in ((u, w), (w, u)):
            for s in (1, -1):
                sel = n @ (s * a) > 0.9
                if not sel.any(): continue
                off, tt, ww = c[sel] @ (s * a), c[sel] @ b, ar[sel]; have = [(q["n"], q["d"]) for q in P if q["kind"] == "wall" and q["n"] @ (s * a) > 0.99]; cand = []
                for t0 in np.arange(tt.min(), tt.max(), 1.5):
                    m = (tt >= t0) & (tt < t0 + 3.0); cand += [(dd, area, t0) for dd, area in peaks(off[m], ww[m], 0.8)]
                for dd, area, t0 in sorted(cand, key=lambda q: -q[1]):
                    nn_, d_ = s * a, dd; mid = (s * a) * dd + b * (t0 + 1.5)                     # 이 조각의 가운데 자리
                    if TILT:
                        m = (tt >= t0) & (tt < t0 + 3.0) & (np.abs(off - dd) < 0.06)
                        if ww[m].sum() > 0.5 and np.ptp(tt[m]) > 1.0:
                            k_, b_ = np.polyfit(tt[m], off[m], 1, w=np.sqrt(ww[m]))                 # 벽을 따라 갈수록 평면에서 얼마나 벗어나는가 → 방향을 그만큼 돌림
                            if abs(math.degrees(math.atan(k_))) < 4.0: nn_ = (s * a) - k_ * b; nn_ /= np.linalg.norm(nn_); d_ = float(np.average(c[sel][m] @ nn_, weights=ww[m])); mid = c[sel][m].mean(0)
                    if all(abs(float(mid @ hn) - hd) >= 0.03 for hn, hd in have): P.append(dict(n=nn_, d=d_, kind="wall", area=area, u=u, local=True)); have.append((nn_, d_)); nloc += 1
        log(f"   조각 벽 평면 {nloc}개를 더함")
    return P, th

def plane_axes(p):
    n = p["n"]
    if p["kind"] == "wall":
        e2 = np.array([0, 0, 1.0]); e1 = np.cross(e2, n)
    else:
        e1 = p["u"]; e2 = np.cross(n, e1)
    return e1, e2

def chunks(p, c, n, ar, max_m=10.0):
    """면을 떨어진 덩어리 · 10 m 조각으로 → [dict(x0, y0, nx, ny)] (면 좌표)"""
    e1, e2 = plane_axes(p)
    sel = (n @ p["n"] > 0.85) & (np.abs(c @ p["n"] - p["d"]) < BAND)
    if not sel.any(): return []
    x, y, a = c[sel] @ e1, c[sel] @ e2, ar[sel]; g = 0.1
    x0, y0 = x.min() - .3, y.min() - .3; W, H = int((x.max() - x0 + .3) / g) + 1, int((y.max() - y0 + .3) / g) + 1
    occ = np.bincount(((y - y0) / g).astype(int) * W + ((x - x0) / g).astype(int), weights=a, minlength=W * H).reshape(H, W)
    lab, k = ndi.label(ndi.binary_dilation(occ > g * g * .2, iterations=3)); out = []
    objs = ndi.find_objects(lab); areas = [occ[sl][lab[sl] == i].sum() for i, sl in enumerate(objs, 1)]
    keep = [i for i, a_ in enumerate(areas, 1) if a_ >= (1.0 if p["kind"] == "wall" else 1.5)]
    if not keep: return []
    owner = lab[tuple(ndi.distance_transform_edt(~np.isin(lab, keep), return_distances=False, return_indices=True))]   # 칸마다 가장 가까운 덩어리
    for i in keep:
        sl, area = objs[i - 1], areas[i - 1]
        bx0, bx1, by0, by1 = x0 + sl[1].start * g - .1, x0 + sl[1].stop * g + .1, y0 + sl[0].start * g - .1, y0 + sl[0].stop * g + .1
        NX, NY = int(math.ceil((bx1 - bx0) / CELL - 1e-6)), int(math.ceil((by1 - by0) / CELL - 1e-6))
        nxp, nyp = int(math.ceil(NX * CELL / max_m - 1e-9)), int(math.ceil(NY * CELL / max_m - 1e-9))
        ex, ey = np.round(np.linspace(0, NX, nxp + 1)).astype(int), np.round(np.linspace(0, NY, nyp + 1)).astype(int)
        for i1 in range(nxp):
            for j1 in range(nyp):
                out.append(dict(x0=bx0 + ex[i1] * CELL, y0=by0 + ey[j1] * CELL, nx=int(ex[i1 + 1] - ex[i1]), ny=int(ey[j1 + 1] - ey[j1]),
                                area=float(area / nxp / nyp), own=(x0, y0, g, owner, i)))
    return out

def cell_points(p, ch, off=0.0):
    e1, e2 = plane_axes(p)
    xs, ys = ch["x0"] + (np.arange(ch["nx"]) + .5) * CELL, ch["y0"] + (np.arange(ch["ny"]) + .5) * CELL
    return (p["n"] * (p["d"] + off))[None, None] + xs[None, :, None] * e1 + ys[:, None, None] * e2      # (ny, nx, 3) — 행 = y 작은 것부터

def classify(p, ch, scene, planes=()):
    """칸마다: sup (면 위에 스캔 면이 있음) · ref (그 색, 선형) · tback (면 뒤로 처음 닿는 거리 — inf 면 뚫림)"""
    P = cell_points(p, ch, 0.10).astype(np.float32)
    d = np.broadcast_to((-p["n"]).astype(np.float32), P.shape)
    t, pid, buv = scene.cast(P.reshape(-1, 3), d.reshape(-1, 3))
    img, hit = scene.shade(t, pid, buv)
    t = t.reshape(P.shape[:2]) - 0.10
    gx0, gy0, gg, owner, oi = ch["own"]
    gi = np.floor((ch["x0"] + (np.arange(ch["nx"]) + .5) * CELL - gx0) / gg).astype(int); gj = np.floor((ch["y0"] + (np.arange(ch["ny"]) + .5) * CELL - gy0) / gg).astype(int)
    inb = ((gj >= 0) & (gj < owner.shape[0]))[:, None] & ((gi >= 0) & (gi < owner.shape[1]))[None, :]
    ch["mine"] = inb & (owner[np.clip(gj, 0, owner.shape[0] - 1)[:, None], np.clip(gi, 0, owner.shape[1] - 1)[None, :]] == oi)
    ch["sup"] = (np.abs(t) <= BAND) & ch["mine"]
    ch["ref"] = vtc.srgb2lin(img.reshape(P.shape)).astype(np.float32)
    ch["tback"] = t
    P2 = cell_points(p, ch, 0.60).astype(np.float32)
    t2, _, _ = scene.cast(P2.reshape(-1, 3), d.reshape(-1, 3)); t2 = t2.reshape(P.shape[:2])
    front = t2 < 0.60 - BAND - 0.015
    if front.any():                                             # 닿은 점이 다른 큰 면 위면 (벽 ↔ 바닥 모서리) 물체가 아님
        X = P2[front] - p["n"].astype(np.float32)[None] * t2[front][:, None]; onp = np.zeros(len(X), bool)
        for q in planes:
            if q is not p and abs(float(q["n"] @ p["n"])) < 0.5: onp |= np.abs(X @ q["n"].astype(np.float32) - q["d"]) < 0.035
        f2 = front.copy(); f2[front] = ~onp; front = f2
    ch["front"] = front

def fill_candidates(p, ch):
    """구멍 칸 중 '면이 이어졌어야 할 자리' — 같은 줄 양쪽에 면이 있고 같은 열에도 면이 있음 (벽은 열의 한쪽이면 됨)"""
    s = ch["sup"]
    L, R = np.maximum.accumulate(s, 1), np.maximum.accumulate(s[:, ::-1], 1)[:, ::-1]
    D, U = np.maximum.accumulate(s, 0), np.maximum.accumulate(s[::-1], 0)[::-1]
    inner = (L & R) & ((D | U) if p["kind"] == "wall" else (D & U))
    return inner & ~s & ~(ch["tback"] < 0.6) & ch["mine"]        # 면 뒤 60 cm 안에 진짜 면이 있으면 (움푹한 곳 · 책장 안) 그대로 둠


# ───────────────────────── 사진 고르기
def view_pass(p, ch, cam, vids, depth_cache, floor_z=0.0):
    """키프레임마다 칸 상태 → 뷰 목록 [(k, idx, q, state)] · through/seen 누적.  state: 1 깊이 일치 · 2 깊이 없음 · 3 뚫고 봄"""
    Pc = cell_points(p, ch).astype(np.float32); ny, nx = Pc.shape[:2]
    cand = ch["sup"] | ch["fillc"]
    w, h, fx, fy, cx, cy = cam["K"]; n = p["n"].astype(np.float32)       # 깊이 그림을 읽으므로 기록된 K 그대로 (S2S_COLOR_FOCAL 을 쓰지 않음 — 깊이는 기록값일 때 가장 잘 맞음)
    g = 8; Pg = Pc[g // 2::g, g // 2::g]; out = []
    thr = np.zeros((ny, nx), np.int32); seen = np.zeros((ny, nx), np.int32); agree = np.zeros((ny, nx), np.int32)
    lo, hi = Pc.reshape(-1, 3).min(0), Pc.reshape(-1, 3).max(0)
    for k in vids:
        Tk = cam["T"][k]; c = Tk[:3, 3].astype(np.float32)
        s = float(c @ n - p["d"])
        if s < 0.15 or s > MAX_VIEW_D or np.any(c < lo - MAX_VIEW_D) or np.any(c > hi + MAX_VIEW_D): continue
        R = Tk[:3, :3].astype(np.float32)
        X = (Pg - c) @ R; z = X[..., 2]
        ok = (z > 0.2) & (np.abs(X[..., 0] / np.maximum(z, 1e-3) * fx + cx - w / 2) < w / 2) & (np.abs(X[..., 1] / np.maximum(z, 1e-3) * fy + cy - h / 2) < h / 2)
        if not ok.any(): continue
        jj, ii = np.nonzero(ok)
        j0, j1, i0, i1 = max(0, jj.min() * g - g), min(ny, (jj.max() + 2) * g), max(0, ii.min() * g - g), min(nx, (ii.max() + 2) * g)
        sub = cand[j0:j1, i0:i1]
        if not sub.any(): continue
        Xs = (Pc[j0:j1, i0:i1][sub] - c); dist = np.linalg.norm(Xs, axis=1); cosv = -(Xs @ n) / dist
        Xc = Xs @ R; z = Xc[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            u, v = Xc[:, 0] / z * fx + cx, Xc[:, 1] / z * fy + cy
        mx, my = 0.03 * w, 0.03 * h
        ok = (z > 0.2) & (dist < MAX_VIEW_D) & (cosv > 0.25) & (u > mx) & (u < w - 1 - mx) & (v > my) & (v < h - 1 - my)
        if ok.sum() < 30: continue
        dimg = depth_cache(k)
        ui, vi = np.clip(np.round(u[ok]).astype(int), 0, w - 1), np.clip(np.round(v[ok]).astype(int), 0, h - 1)
        dd = dimg[vi, ui]; zz = z[ok]; tol = 0.04 + 0.012 * zz
        st = np.where(dd <= 0, 2, np.where(np.abs(dd - zz) <= tol, 1, np.where(dd > zz + 0.15, 3, 0))).astype(np.uint8)
        res = (zz / cam["fxf"]) / np.maximum(cosv[ok], 1e-3)                       # 사진 화소 하나가 면에서 차지하는 길이 (m)
        q = np.minimum(1.0, (CELL / TPC) / res) ** 0.5 * (0.4 + 0.6 * cosv[ok]) * cam["sharp"][k]
        flat = (np.nonzero(sub.ravel())[0][ok])
        sj, si = np.unravel_index(flat, sub.shape); idx = ((sj + j0) * nx + (si + i0)).astype(np.int32)
        np.add.at(seen.ravel(), idx, 1); np.add.at(thr.ravel(), idx[st == 3], 1); np.add.at(agree.ravel(), idx[st == 1], 1)
        keep = st > 0
        if keep.sum() >= 30: out.append((k, idx[keep], q[keep].astype(np.float32), st[keep]))
    return out, thr, seen, agree

def decide_fill(p, ch, thr, seen, agree):
    """구멍 덩어리마다: 채움 방식 0 안 채움 · 1 사진 한 장 (거울 · 창 · 깊이가 안 잡힌 면) · 2 주변 색"""
    lab, k = ndi.label(ch["fillc"]); mode = np.zeros(ch["sup"].shape, np.uint8); info = []
    e1, e2 = plane_axes(p); sup = ch["sup"]
    for i, sl in enumerate(ndi.find_objects(lab), 1):
        m = lab[sl] == i; area = m.sum() * CELL * CELL
        if area < 0.01: mode[sl][m] = 2; continue
        ring = ndi.binary_dilation(m, iterations=2) & ~m
        gs = (slice(max(0, sl[0].start - 2), sl[0].stop + 2), slice(max(0, sl[1].start - 2), sl[1].stop + 2))
        mm = np.zeros(sup[gs].shape, bool); mm[sl[0].start - gs[0].start:sl[0].start - gs[0].start + m.shape[0], sl[1].start - gs[1].start:sl[1].start - gs[1].start + m.shape[1]] = m
        ring = ndi.binary_dilation(mm, iterations=2) & ~mm; enc = float(sup[gs][ring].mean()) if ring.any() else 0.0
        t, s = thr[sl][m], seen[sl][m]
        through = float((t >= 2).mean()); unseen = float((s == 0).mean())
        ylow = ch["y0"] + sl[0].start * CELL
        on_floor = p["kind"] == "wall" and ylow < 0.12
        if p["kind"] == "wall":
            if through > 0.3:   md = 1 if (enc > 0.7 and not on_floor and area <= 6.0) else 0      # 뚫고 봄: 바닥에 닿으면 문 → 둠, 벽에 둘러싸였으면 거울 · 창
            else:               md = 1 if (unseen < 0.5 and enc > 0.7) else 2
            if md and area > 12.0: md = 0
        else:
            if through > 0.3 or area > (30.0 if abs(p["d"]) < 0.1 or p["n"][2] < 0 else 0.3): md = 0
            else: md = 2
        mode[sl][m] = md
        if area >= 0.05: info.append(dict(area=round(float(area), 2), through=round(through, 2), unseen=round(unseen, 2), enclosed=round(enc, 2), on_floor=bool(on_floor), mode=int(md)))
    ch["fmode"] = mode; ch["holes"] = info

def clean_mask(ch, kind=None):
    """판은 '넓고 단단한' 곳만: 폭 10 cm 가 안 되는 띠(책장 테두리 · 문틀 · 가는 조각)는 빼고, 바늘구멍은 메우고, 0.1 m² 안 되는 섬은 뺌.
    네모 모양으로 다듬으므로 가장자리가 곧아짐"""
    sup, fm = ch["sup"], ch["fmode"]; zone = ndi.binary_dilation(ch["front"], iterations=3); ch["zone"] = zone
    # S2S_FLAT_ZONES: 가구가 앞을 가린 자리(zone)도 스캔 면이 평면 위에 있으면 판에 넣음 — 모양은 평평하게, 색은 사진 대신 스캔 색(bake 가 zone 에서는 사진을 쓰지 않음).
    # 가구가 촘촘한 방(강의실)은 벽 · 바닥의 대부분이 가구에 가려 판에서 빠졌다(벽 28 % · 바닥 39 % 만 판). 바닥 · 천장은 기울어 보이는 칸(자세가 흔들려 휜 자리)도 빼지 않음.
    FZ = os.environ.get("S2S_FLAT_ZONES", "0") != "0"; flat_h = FZ and kind == "horiz"
    # 기울어진 곳 (살짝 열린 문 · 휜 판): 면에서 뜬 정도가 자리마다 달라지는 칸. 축에 맞춘 판 여러 장으로 계단처럼 잘리므로 판을 놓지 않음
    if sup.any():
        tb, den = nblur(np.where(sup, ch["tback"], 0).astype(np.float32), sup, 4.0)
        gy, gx = np.gradient(tb); tilt = sup & (den > 0.4) & (np.hypot(gx, gy) / CELL > 0.04)
        lab_, n_ = ndi.label(tilt)
        if n_: tilt &= (np.bincount(lab_.ravel()) >= 150)[lab_]                 # 0.06 m² 넘게 이어진 곳만
        tilt = ndi.binary_dilation(tilt, iterations=4); ch["tilt_cells"] = int((tilt & sup).sum())
        if not flat_h: sup = sup & ~tilt; fm = np.where(tilt, 0, fm).astype(np.uint8)
    sheet = (sup | (fm > 0)) if FZ else (sup | (fm > 0)) & ~zone
    recess = ((ch["tback"] < 0.6) & ~sup) | (zone & ~sup if FZ else zone)
    closed = sheet | (ndi.binary_closing(sheet, structure=np.ones((3, 3), bool)) & ~recess & ch["mine"])
    solid = ndi.binary_opening(closed, structure=np.ones((5, 5), bool))
    lab, k = ndi.label(solid)
    if k:
        cnt = np.bincount(lab.ravel()); solid &= (cnt >= 1250)[lab]                     # 0.5 m² 안 되는 조각(책장 칸 · 작은 판)은 건드리지 않음
    # 기울어진 면(살짝 열린 문 · 휜 판)은 축에 맞춘 판 여러 장으로 계단처럼 잘리므로 건드리지 않음: 덩어리마다 면에서 뜬 정도의 기울기를 잼
    lab, k = ndi.label(solid); ch["tilted"] = 0
    for i, sl in enumerate(ndi.find_objects(lab), 1):
        m = (lab[sl] == i) & sup[sl]
        if m.sum() < 200: continue
        jj, ii = np.nonzero(m); t = ch["tback"][sl][m].astype(np.float64)
        A = np.c_[ii * CELL, jj * CELL, np.ones(len(ii))]; co = np.linalg.lstsq(A, t, rcond=None)[0]
        if math.hypot(co[0], co[1]) > 0.03 and not flat_h:      # 1 m 에 3 cm 넘게 기울면
            solid[sl][lab[sl] == i] = False; ch["tilted"] += 1
    add = solid & ~sheet
    ch["sup"] = sup & solid; fm = np.where(solid, fm, 0).astype(np.uint8); fm[add] = 2; ch["fmode"] = fm

def offplane(p, ch, cam, k, cache):
    """사진 k 와, 조금 떨어진 자리에서 찍은 가까운 시각의 사진을 면에 펴서 견줌 (작은 키프레임 그림으로 — 영상을 더 읽지 않음).
    면 위의 무늬는 둘이 같고, 면 앞에 떠 있는 것(의자 다리 · 선)과 반사는 자리가 달라짐 → 그런 칸 (칸 격자, 행 = 아래부터).
    한 칸(2 cm) 어긋남은 봐줌 (자세 오차 · 면에서 살짝 뜬 포스터가 걸리지 않게)"""
    T, t = cam["T"], cam["t"]; c0 = T[k][:3, 3]; h, w = ch["sup"].shape
    best = None
    for dk in range(1, 60):
        for k2 in (k - dk, k + dk):
            if 0 <= k2 < len(t) and abs(t[k2] - t[k]) < 10.0 and 0.4 <= np.linalg.norm(T[k2][:3, 3] - c0) <= 1.5: best = k2; break
        if best is not None: break
    if best is None: return np.zeros((h, w), bool)
    S = np.array([[TPC, 0, (TPC - 1) / 2], [0, TPC, (TPC - 1) / 2], [0, 0, 1.0]])
    def flat(kk):
        if kk not in cache: cache[kk] = cv2.imread(cam["color"][kk])[:, :, ::-1]
        Hm = homography(p, ch, T[kk], cam.get("Kc", cam["K"])[2:]) @ S          # 키프레임 색 그림(256×192)을 펴므로 사진용 내부 값 (S2S_COLOR_FOCAL)
        im = cv2.warpPerspective(cache[kk], Hm, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
        ok = cv2.warpPerspective(np.full(cache[kk].shape[:2], 255, np.uint8), Hm, (w, h), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP) > 0
        ok = ndi.binary_erosion(ok, iterations=3, border_value=1)
        return cv2.GaussianBlur(im.astype(np.float32) / 255, (0, 0), 1.0), ok
    a, oa = flat(k); b, ob = flat(best); both = oa & ob
    if both.sum() < 50: return np.zeros((h, w), bool)
    b = b * np.median((a[both] + 0.02) / (b[both] + 0.02), 0); k3 = np.ones((3, 3), np.uint8)
    d = np.maximum(a - cv2.dilate(b, k3), cv2.erode(b, k3) - a).max(-1)
    bad = (d > 0.08) & both
    lab, n = ndi.label(bad)
    if n: bad &= (np.bincount(lab.ravel()) >= 4)[lab]
    return ndi.binary_dilation(bad, iterations=2)[::-1]

def select_views(p, ch, cam, views, cache, max_views=60):
    """욕심쟁이: 지금보다 뚜렷이 나은 칸이 가장 많은 사진부터. 뽑힌 사진은 '면 밖 검사'(offplane)를 하고, 걸린 칸을 뺀 뒤 다시 뽑음 (최대 3번).
    → 칸마다 사진 번호 label (-1 없음) · 쓸 사진 목록"""
    ny, nx = ch["sup"].shape; N = ny * nx
    use = []
    for k, idx, q, st in views:
        ok = (ch["sup"].ravel()[idx] & (st == 1)) | ((ch["fmode"].ravel()[idx] == 1) & ~ch["sup"].ravel()[idx])
        if ok.sum() >= 30: use.append([k, idx[ok], q[ok]])
    def greedy():
        sup, fm = ch["sup"].ravel(), ch["fmode"].ravel()
        label = np.full(N, -1, np.int32); best = np.zeros(N, np.float32); picked = []
        lab, kk = ndi.label(ch["fmode"] == 1)                   # 사진 한 장으로 채울 구멍(거울 · 창): 가장 잘 덮는 사진 하나로 고정
        for i in range(1, kk + 1):
            cells = np.nonzero((lab == i).ravel())[0]; bestv, bs = None, 0
            inc = np.zeros(N, bool); inc[cells] = True
            for vi, (k, idx, q) in enumerate(use):
                m = inc[idx]
                if m.sum() < 0.9 * len(cells): continue
                s = q[m].sum()
                if s > bs: bestv, bs = vi, s
            if bestv is None: ch["fmode"].ravel()[cells] = 2; continue
            k, idx, q = use[bestv]
            if k not in picked: picked.append(k)
            m = inc[idx]; label[idx[m]] = k; best[idx[m]] = 9.0
        gain = lambda idx, q: float(np.maximum(0, q - 1.25 * best[idx]).sum())
        heap = [(-gain(idx, q), vi) for vi, (k, idx, q) in enumerate(use)]; heapq.heapify(heap)
        stop = max(150.0, 0.004 * (sup.sum() + (fm == 1).sum()))
        while heap and len(picked) < max_views:
            g, vi = heapq.heappop(heap); k, idx, q = use[vi]; g2 = gain(idx, q)
            if heap and g2 < -heap[0][0] - 1e-6:
                heapq.heappush(heap, (-g2, vi)); continue
            if g2 < stop: break
            m = q > 1.25 * best[idx]
            label[idx[m]] = k; best[idx[m]] = q[m]
            if k not in picked: picked.append(k)
        extra = 0
        while extra < 25:                                       # 아직 사진이 없는 칸만 보고 더 뽑음
            bg, bv = 0, None
            for vi, (k, idx, q) in enumerate(use):
                g = int(((label[idx] < 0) & (q > 0.15)).sum())
                if g > bg: bg, bv = g, vi
            if bv is None or bg < 60: break
            k, idx, q = use[bv]; m = (label[idx] < 0) & (q > 0.15); label[idx[m]] = k; best[idx[m]] = q[m]; extra += 1
            if k not in picked: picked.append(k)
        return label, picked
    checked = set(); removed = 0
    for rnd in range(3):
        label, picked = greedy()
        new = [k for k in picked if k not in checked]
        if not new: break
        hit = 0
        for u in use:
            if u[0] in new:
                bad = offplane(p, ch, cam, u[0], cache).ravel()[u[1]] & ch["sup"].ravel()[u[1]]
                hit += int((bad & (label[u[1]] == u[0])).sum()); removed += int(bad.sum())
                u[1], u[2] = u[1][~bad], u[2][~bad]; checked.add(u[0])
        if hit < 25: 
            for u in use:                                       # 마지막으로 걸린 칸만 빼고 끝
                if u[0] in new: v = np.zeros(N, bool); v[u[1]] = True; label[(label == u[0]) & ~v] = -1
            break
    else:
        label, picked = greedy()
    for u in use:
        v = np.zeros(N, bool); v[u[1]] = True; label[(label == u[0]) & ~v] = -1
    ch["offplane_cells"] = removed
    valid = {}
    for k, idx, q in use:
        if k in picked:
            v = np.zeros(N, bool); v[idx] = True; valid[k] = v.reshape(ny, nx)
    # 덩어리 단위로 다듬기: 작은 조각 사진은 없애고, 사진 없는 칸은 옆 사진이 볼 수 있으면 그 사진으로
    label = label.reshape(ny, nx); fixed = ch["fmode"] == 1
    for k in picked:
        lab, n = ndi.label(label == k)
        if n:
            small = (np.bincount(lab.ravel()) < 30)[lab] & (lab > 0) & ~fixed; label[small] = -1
    for it in range(4):
        grew = 0
        for k in picked:
            g = ndi.binary_dilation(label == k, iterations=2) & (label < 0) & valid[k]
            label[g] = k; grew += int(g.sum())
        if not grew: break
    picked = [k for k in picked if (label == k).any()]
    ch["label"] = label; ch["views"] = picked; ch["valid"] = {k: valid[k] for k in picked}
    rest = sorted(((q.sum(), k, idx) for k, idx, q in use if k not in picked and len(idx) > 1500), key=lambda r: -r[0])
    ch["held"] = []
    for s, k, idx in rest:                                      # 검증용: 안 뽑힌 사진 가운데 면을 많이 본 것 몇 장
        if all(abs(k - k2) > 8 for k2, _ in ch["held"]) and all(abs(k - k2) > 3 for k2 in picked):
            v = np.zeros(N, bool); v[idx] = True; ch["held"].append((k, v.reshape(ny, nx)))
        if len(ch["held"]) == 3: break


# ───────────────────────── 굽기
def homography(p, ch, Tk, Kf):
    """텍셀 (x 오른쪽, y 아래 · 위가 면의 +e2) → 사진 화소"""
    e1, e2 = plane_axes(p); ts = CELL / TPC; Hh = ch["ny"] * TPC
    o = p["n"] * p["d"] + e1 * ch["x0"] + e2 * (ch["y0"] + Hh * ts)
    A = np.stack([e1 * ts, -e2 * ts, o + e1 * ts / 2 - e2 * ts / 2], 1)          # 텍셀 중심
    R, c = Tk[:3, :3], Tk[:3, 3]; fx, fy, cx, cy = Kf
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    return K @ R.T @ (A - np.c_[np.zeros(3), np.zeros(3), c])

def up(a, flip=True, interp=cv2.INTER_NEAREST):
    """칸 배열 (행 = y 아래부터) → 텍셀 그림 (행 0 = 위)"""
    a = a[::-1] if flip else a
    return cv2.resize(a.astype(np.float32) if a.dtype == bool else a, (a.shape[1] * TPC, a.shape[0] * TPC), interpolation=interp)

def nblur(img, mask, sig):
    m = mask.astype(np.float32); k = 0
    num = cv2.GaussianBlur(img * (m[..., None] if img.ndim == 3 else m), (k, k), sig); den = cv2.GaussianBlur(m, (k, k), sig)
    return num / np.maximum(den[..., None] if img.ndim == 3 else den, 1e-4), den

def warp(photo, H, size, region):
    """사진 → 텍셀 그림의 region (x0, y0, w, h) 만. 줄여 찍히는 비율만큼 사진을 먼저 줄임 (계단 방지)"""
    x0, y0, w, h = region
    Tm = np.array([[1, 0, x0], [0, 1, y0], [0, 0, 1.0]]); Hc = H @ Tm
    pts = np.array([[0, 0, 1], [w, 0, 1], [w, h, 1], [0, h, 1], [w / 2, h / 2, 1]], float).T
    def jac(x, y):
        q = Hc @ np.array([[x, x + 1, x], [y, y, y + 1], [1, 1, 1.0]]); q = q[:2] / q[2]
        return min(np.linalg.norm(q[:, 1] - q[:, 0]), np.linalg.norm(q[:, 2] - q[:, 0]))
    r = float(np.median([jac(x, y) for x, y in ((w * .25, h * .25), (w * .75, h * .25), (w * .5, h * .5), (w * .25, h * .75), (w * .75, h * .75))]))
    if r > 1.6:
        s = 1.0 / min(r / 1.2, 8.0)
        photo = cv2.resize(photo, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        Hc = np.diag([s, s, 1.0]) @ np.array([[1, 0, 0.5 * (1 - 1 / s) * s], [0, 1, 0.5 * (1 - 1 / s) * s], [0, 0, 1.0]]) @ Hc if False else np.array([[s, 0, (s - 1) / 2], [0, s, (s - 1) / 2], [0, 0, 1.0]]) @ Hc
    return cv2.warpPerspective(photo, Hc, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)

def align(photo, H, refc, mask):
    """사진을 면에 편 것과 기준 색(칸 격자, 행 0 = 위)을 견줘 어긋난 양 → 텍셀 좌표에서 H 뒤에 곱할 이동 행렬 · 이동량(칸)"""
    I3 = np.eye(3); jj, ii = np.nonzero(mask)
    if len(jj) < 400: return I3, 0.0
    ny, nx = mask.shape; y0, y1, x0, x1 = max(0, jj.min() - 4), min(ny, jj.max() + 5), max(0, ii.min() - 4), min(nx, ii.max() + 5)
    w, h = x1 - x0, y1 - y0
    if w < 24 or h < 24: return I3, 0.0
    S0 = np.array([[TPC, 0, (TPC - 1) / 2], [0, TPC, (TPC - 1) / 2], [0, 0, 1.0]])
    B = cv2.cvtColor(warp(photo, H @ S0, (nx, ny), (x0, y0, w, h)), cv2.COLOR_RGB2GRAY).astype(np.float32) / 255
    A = cv2.cvtColor(np.clip(vtc.lin2srgb(refc[y0:y1, x0:x1]), 0, 1).astype(np.float32), cv2.COLOR_RGB2GRAY)
    m = mask[y0:y1, x0:x1].astype(np.float32); bp = lambda x: (cv2.GaussianBlur(x, (0, 0), 0.8) - cv2.GaussianBlur(x, (0, 0), 4.0)) * m
    A, B = bp(A), bp(B)
    if A[m > 0].std() < 0.004 or B[m > 0].std() < 0.004: return I3, 0.0
    (sx, sy), resp = cv2.phaseCorrelate(A, B, cv2.createHanningWindow((w, h), cv2.CV_32F))
    if resp < 0.12 or math.hypot(sx, sy) > 4.5 or math.hypot(sx, sy) < 0.1: return I3, 0.0
    def ncc(tx, ty):
        Bs = cv2.warpAffine(B, np.array([[1, 0, tx], [0, 1, ty]], np.float32), (w, h), flags=cv2.INTER_LINEAR)
        a, b = A[m > 0], Bs[m > 0]; return float((a * b).mean() / (a.std() * b.std() + 1e-9))
    n0 = ncc(0, 0); best = max(((ncc(sx, sy), sx, sy), (ncc(-sx, -sy), -sx, -sy)))
    if best[0] < n0 + 0.03: return I3, 0.0
    return np.array([[1, 0, -best[1] * TPC], [0, 1, -best[2] * TPC], [0, 0, 1.0]]), math.hypot(sx, sy)

def bake(p, ch, cam, photos, small_cache):
    """→ ch['tex'] (uint8 sRGB, 행 0 = 위) · ch['photo_frac'] · 검증 점수"""
    ny, nx = ch["sup"].shape; Hh, Ww = ny * TPC, nx * TPC
    sheet = ch["sup"] | (ch["fmode"] > 0)
    acc = np.zeros((Hh, Ww, 3), np.float32); wsum = np.zeros((Hh, Ww), np.float32)
    lab = ch["label"]
    # 기준 색 (지금 메쉬의 색): 면 위 칸은 그대로, 채울 칸은 주변에서 번져 옴
    supc = ch["sup"]; ref = ch["ref"].copy()
    if (~supc & sheet).any():
        r8 = (np.clip(vtc.lin2srgb(ref), 0, 1) * 255).astype(np.uint8)
        r8 = cv2.inpaint(r8, ((~supc) & ndi.binary_dilation(sheet, iterations=2)).astype(np.uint8), 5, cv2.INPAINT_TELEA) if supc.any() else r8
        big, den = nblur(ref, supc, 12.0)
        fillv = np.where((den > 0.02)[..., None], big, vtc.srgb2lin(r8.astype(np.float32) / 255))
        ref = np.where(supc[..., None], ref, fillv)
    if sheet.any():                                             # 판 밖은 판 안의 색을 이어 붙임 (흰 바탕 · 물체 색이 가장자리로 번져 테두리 선이 생기지 않게)
        ext = ref.copy(); done = sheet.copy()
        for sg in (1.5, 4.0, 12.0):
            e_, den_ = nblur(ref, sheet, sg); new = ~done & (den_ > 0.02); ext[new] = e_[new]; done |= new
        ref = ext
    ref_t = np.clip(cv2.resize(ref[::-1], (Ww, Hh), interpolation=cv2.INTER_LINEAR), 0, None)
    sig = 0.12 / CELL; refc = ref[::-1]; supf = supc[::-1]
    for k in ch["views"]:
        m = (lab == k)
        if not m.any() or k not in photos: continue
        jj, ii = np.nonzero(m[::-1]); pad = 3
        y0, y1, x0, x1 = max(0, jj.min() - pad) * TPC, min(ny, jj.max() + 1 + pad) * TPC, max(0, ii.min() - pad) * TPC, min(nx, ii.max() + 1 + pad) * TPC
        H = homography(p, ch, ch.get("Tp", cam["T"])[k], cam["Kf"][k])
        Ta, sh = align(photos[k], H, refc, m[::-1] & supf); H = H @ Ta
        if sh: ch.setdefault("shifts", []).append(sh)
        img = vtc.srgb2lin(warp(photos[k], H, (Ww, Hh), (x0, y0, x1 - x0, y1 - y0)).astype(np.float32) / 255)
        # 색 고정 (사진마다): 넓은 색은 지금 메쉬 색을 따르게 (얼룩 · 이음매 방지), 세밀한 무늬만 사진에서
        cs = (slice(y0 // TPC, y1 // TPC), slice(x0 // TPC, x1 // TPC)); cw, chh = (x1 - x0) // TPC, (y1 - y0) // TPC
        mk = ch["valid"][k][::-1][cs] & supf[cs]
        if mk.sum() >= 20:
            si = cv2.resize(img, (cw, chh), interpolation=cv2.INTER_AREA)
            lo_i, den = nblur(si, mk, sig); lo_r, _ = nblur(refc[cs], mk, sig)
            rt = np.clip((lo_r + 2e-3) / (lo_i + 2e-3), 0.4, 2.5); g = np.median(rt[mk], 0)
            wgt = np.clip(den / 0.3, 0, 1)[..., None]; rt = (rt * wgt + g * (1 - wgt)).astype(np.float32)
            img *= cv2.resize(rt, (x1 - x0, y1 - y0), interpolation=cv2.INTER_LINEAR)
        vk = ch["valid"][k][::-1][cs]
        wk = cv2.GaussianBlur(up(m)[y0:y1, x0:x1], (0, 0), 1.2 * TPC) * cv2.resize(vk.astype(np.float32), (x1 - x0, y1 - y0), interpolation=cv2.INTER_NEAREST)
        acc[y0:y1, x0:x1] += img * wk[..., None]; wsum[y0:y1, x0:x1] += wk
    has = wsum > 1e-3
    comp = acc / np.maximum(wsum, 1e-3)[..., None]
    small = lambda a: cv2.resize(a, (nx, ny), interpolation=cv2.INTER_AREA)
    out = comp
    a = np.clip((cv2.GaussianBlur(has.astype(np.float32), (0, 0), 1.5 * TPC) - 0.5) * 2, 0, 1)[..., None] * has[..., None]
    if ch["zone"].any():
        dz = ndi.distance_transform_edt(~ch["zone"]).astype(np.float32)
        a = a * np.clip(cv2.resize(dz[::-1], (Ww, Hh), interpolation=cv2.INTER_LINEAR) / 4.0 - 0.25, 0, 1)[..., None]
    out = out * a + ref_t * (1 - a)
    ch["photo_frac"] = float((small(has.astype(np.float32))[sheet[::-1]] > 0.5).mean()) if sheet.any() else 0.0
    # 검증: 안 쓴 사진과 견줌 (전 = 지금 메쉬 색 · 후 = 구운 것) — 무늬가 사진과 더 닮았나
    sc = []; w2, h2 = Ww // 2, Hh // 2; harm = np.zeros((h2, w2), np.float32); cover = np.zeros((h2, w2), np.float32)
    g = lambda x: cv2.cvtColor(np.clip(vtc.lin2srgb(x), 0, 1).astype(np.float32), cv2.COLOR_RGB2GRAY)
    band = lambda x: cv2.GaussianBlur(x, (0, 0), 2.5) - cv2.GaussianBlur(x, (0, 0), 10.0)
    loc = lambda x: cv2.GaussianBlur(x, (0, 0), 12.0)
    def lncc(x, y):
        mx, my = loc(x), loc(y); vx, vy = loc(x * x) - mx * mx, loc(y * y) - my * my
        return (loc(x * y) - mx * my) / np.sqrt(np.maximum(vx, 1e-8) * np.maximum(vy, 1e-8)), vx
    bb_, ba_ = band(g(cv2.resize(ref_t, (w2, h2), interpolation=cv2.INTER_AREA))), band(g(cv2.resize(out, (w2, h2), interpolation=cv2.INTER_AREA)))
    for k, vm in ch["held"]:
        if k not in photos: continue
        H = homography(p, ch, ch.get("Tp", cam["T"])[k], cam["Kf"][k]) @ np.diag([2.0, 2.0, 1.0]) @ np.array([[1, 0, .25], [0, 1, .25], [0, 0, 1.0]])
        ph = vtc.srgb2lin(warp(photos[k], H, (w2, h2), (0, 0, w2, h2)).astype(np.float32) / 255)
        mk = cv2.resize(up(vm & supc), (w2, h2), interpolation=cv2.INTER_NEAREST) > 0.5
        mk = ndi.binary_erosion(mk, iterations=6)
        if mk.sum() < 5000: continue
        bp_ = band(g(ph)); cc = lambda x, y: float(np.corrcoef(x, y)[0, 1]) if x.std() > 1e-5 and y.std() > 1e-5 else 0.0
        def al(t_):                                             # 안 쓴 사진을 t_ 와 가장 잘 맞는 자리로 (±8 cm)
            P4, T4, M4 = bp_[::2, ::2], t_[::2, ::2], mk[::2, ::2]; tm = T4[M4]; bs, bd = -2.0, (0, 0)
            if tm.size < 500: return bp_
            for dy in range(-4, 5):
                for dx in range(-4, 5):
                    c_ = cc(np.roll(P4, (dy, dx), (0, 1))[M4], tm)
                    if c_ > bs: bs, bd = c_, (dy, dx)
            return cv2.warpAffine(bp_, np.array([[1, 0, 2 * bd[1]], [0, 1, 2 * bd[0]]], np.float32), (w2, h2), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        bpb_, bpa_ = al(bb_), al(ba_); bb, ba = bb_[mk], ba_[mk]
        sc.append((cc(bpb_[mk], bb), cc(bpa_[mk], ba), float(bp_[mk].std())))
        nb, vp = lncc(bpb_, bb_); na, _ = lncc(bpa_, ba_)
        harm += (mk & (nb - na > 0.3) & (vp > 0.004 ** 2)).astype(np.float32); cover += mk
    ch["score"] = [float(np.mean([s[0] for s in sc])), float(np.mean([s[1] for s in sc])), float(np.mean([s[2] for s in sc]))] if sc else None
    ch["rolled_back"] = bool(sc) and ch["score"][1] < ch["score"][0] - 0.25 and ch["score"][2] > 0.004      # 크게 나빠진 판만 (반짝이는 화이트보드는 보는 자리마다 반사가 달라 점수가 조금 떨어짐 — 그건 되돌리지 않음)
    ch["reverted_m2"] = 0.0
    if ch["rolled_back"]: out = ref_t
    elif sc and (harm > 0).any():
        r = ((harm / np.maximum(cover, 1)) > 0.5)
        lab_, n_ = ndi.label(r)
        if n_: r &= (np.bincount(lab_.ravel()) >= 2500)[lab_]
        r = r.astype(np.float32)
        r = np.clip(cv2.GaussianBlur(cv2.dilate(r, np.ones((9, 9), np.uint8)), (0, 0), 6.0), 0, 1)
        ch["reverted_m2"] = float((r > 0.5).sum() * (CELL / TPC * 2) ** 2)
        r = cv2.resize(r, (Ww, Hh), interpolation=cv2.INTER_LINEAR)[..., None]; out = out * (1 - r) + ref_t * r
    ch["tex"] = (np.clip(vtc.lin2srgb(out), 0, 1) * 255 + .5).astype(np.uint8)

def sheet_mesh(p, ch):
    """판 칸 → 네모 묶음 (가로로 이어 붙이고 같은 줄끼리 세로로 합침) → v, f, uv"""
    e1, e2 = plane_axes(p); m0 = ch["sup"] | (ch["fmode"] > 0); ny0, nx0 = m0.shape; SUBD = 2
    if p["kind"] == "wall":                                     # 바닥 가까이까지 온 벽은 바닥 선(z=0)까지 곧게
        j8 = int(np.clip(round((0.10 - ch["y0"]) / CELL), 0, ny0 - 1)); j0 = int(np.clip(math.floor((0.0 - ch["y0"]) / CELL), 0, ny0 - 1))
        if j8 > j0: m0 = m0.copy(); m0[j0:j8] |= m0[j8][None, :] & ~((ch["tback"][j0:j8] < 0.6) & ~ch["sup"][j0:j8])
    big = cv2.resize(m0.astype(np.float32), (nx0 * SUBD, ny0 * SUBD), interpolation=cv2.INTER_NEAREST)
    m = cv2.GaussianBlur(big, (0, 0), 1.6) > 0.42; ny, nx = m.shape; cell = CELL / SUBD; ch["geom"] = m
    rects = []; open_ = {}
    for j in range(ny):
        row = m[j]; d = np.diff(np.r_[0, row.astype(np.int8), 0]); runs = list(zip(np.nonzero(d == 1)[0], np.nonzero(d == -1)[0])); new = {}
        for r in runs:
            new[r] = open_.pop(r, j)
        for r, j0 in open_.items(): rects.append((r[0], r[1], j0, j))
        open_ = new
    for r, j0 in open_.items(): rects.append((r[0], r[1], j0, ny))
    if not rects: return None
    R = np.array(rects, float); n = len(R)
    x0, x1, y0, y1 = ch["x0"] + R[:, 0] * cell, ch["x0"] + R[:, 1] * cell, ch["y0"] + R[:, 2] * cell, ch["y0"] + R[:, 3] * cell
    xy = np.stack([np.c_[x0, y0], np.c_[x1, y0], np.c_[x1, y1], np.c_[x0, y1]], 1).reshape(-1, 2)
    v = (p["n"] * (p["d"] + OFF))[None] + xy[:, :1] * e1 + xy[:, 1:] * e2
    uv = np.c_[(xy[:, 0] - ch["x0"]) / (nx * cell), (xy[:, 1] - ch["y0"]) / (ny * cell)]
    b = np.arange(n)[:, None] * 4
    f = np.vstack([np.c_[b, b + 1, b + 2], np.c_[b, b + 2, b + 3]])
    return v.astype(np.float32), f, uv.astype(np.float32)


# ───────────────────────── 사진 읽기
def read_frames(video, rows, small=None):
    """영상에서 줄 번호의 프레임만 → {줄: RGB}. 프레임의 시각으로 자리를 찾아 정확히 그 프레임을 읽음 (vtc.read_frames_exact)"""
    return vtc.read_frames_exact(video, rows)


# ───────────────────────── 배경막
def backdrop(G, planes, log):
    """경계벽(Boundary)을 천장까지 올리고 천장 덮개를 얹어 보이는 막으로. 색은 주변에서: 천장 덮개 = 가까운 천장 색이 번져 들어옴,
    벽 = 그 자리에서 가장 가까운 스캔 면의 색 (책장 뒤는 책장 색). → (v, f, c sRGB)"""
    from scipy.spatial import cKDTree
    bv, bf, _ = G["Boundary"]; V, F, C = G["Visual"]
    cc, nn, ar = face_data(V, F); colf = vtc.srgb2lin(C[F[:, 0]]).astype(np.float32)
    g = 0.10; lo = bv[:, :2].min(0) - 0.3; hi = bv[:, :2].max(0) + 0.3
    W, H = int((hi[0] - lo[0]) / g) + 1, int((hi[1] - lo[1]) / g) + 1
    ce = (nn[:, 2] < -0.7) & (cc[:, 2] > 1.8)
    ix, iy = ((cc[ce, 0] - lo[0]) / g).astype(int), ((cc[ce, 1] - lo[1]) / g).astype(int); ok = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
    idx = iy[ok] * W + ix[ok]; w = ar[ce][ok]
    den = np.bincount(idx, w, W * H); m = (den > g * g * 0.3).reshape(H, W)
    zimg = (np.bincount(idx, w * cc[ce, 2][ok], W * H) / np.maximum(den, 1e-9)).reshape(H, W).astype(np.float32)
    cimg = np.stack([np.bincount(idx, w * colf[ce][ok][:, k], W * H) / np.maximum(den, 1e-9) for k in range(3)], 1).reshape(H, W, 3).astype(np.float32)
    zf, cf, mf = np.where(m, zimg, 0), np.where(m[..., None], cimg, 0), m.copy()
    if m.any():
        for sig in (1.5, 4, 10, 25, 60):
            zb, d = nblur(zimg, m, sig); cb, _ = nblur(cimg, m, sig); new = ~mf & (d > 1e-3)
            zf[new] = zb[new]; cf[new] = cb[new]; mf |= new
        zf[~mf] = np.median(zimg[m]); cf[~mf] = np.median(cimg[m], 0)
    else:
        zf[:] = float(np.percentile(V[:, 2], 99.5)); cf[:] = 0.6
    ztop = (float(np.percentile(zimg[m], 99.5)) if m.any() else float(zf.max())) + 0.04       # 덮개는 가장 높은 천장 바로 위에 평평하게 — 진짜 천장보다 내려오지 않음
    zf = np.full_like(zf, ztop); cf = cv2.GaussianBlur(cf, (0, 0), 1.0)
    # 천장 덮개: 전체를 25 cm 격자로 (천장이 있는 곳은 그 뒤에 숨음), 색은 가까운 천장 색이 번져 온 것
    st = 3; gj, gi = np.arange(0, H + st, st).clip(0, H - 1), np.arange(0, W + st, st).clip(0, W - 1)
    GJ, GI = np.meshgrid(gj, gi, indexing="ij"); nj, ni = GJ.shape
    capv = np.c_[lo[0] + (GI.ravel() + .5) * g, lo[1] + (GJ.ravel() + .5) * g, np.full(GI.size, ztop)].astype(np.float32); capc = cf[GJ.ravel(), GI.ravel()]
    q0 = (np.arange(nj - 1)[:, None] * ni + np.arange(ni - 1)[None, :]).ravel()
    capf = np.vstack([np.c_[q0, q0 + ni + 1, q0 + 1], np.c_[q0, q0 + ni, q0 + ni + 1]]); jj = q0
    # 벽: 경계벽 조각마다 20 cm 줄로 나눠 천장 높이까지, 색은 가장 가까운 스캔 면
    tri = bv[bf]; tn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); segs = set()
    for t, nr in zip(tri[:, :, :2], tn):
        u = np.unique(np.round(t, 3), axis=0)
        if len(u) == 2:
            a_, b_ = u
            if (b_[1] - a_[1]) * nr[0] - (b_[0] - a_[0]) * nr[1] < 0: a_, b_ = b_, a_
            segs.add((tuple(a_), tuple(b_)))
    segs = np.array(sorted(segs), np.float32)                   # (n, 2, 2)
    sub = slice(None, None, max(1, len(cc) // 400000)); tree = cKDTree(cc[sub]); csub = colf[sub]
    def cap_z(p): return zf[np.clip(((p[:, 1] - lo[1]) / g).astype(int), 0, H - 1), np.clip(((p[:, 0] - lo[0]) / g).astype(int), 0, W - 1)]
    top = np.maximum(cap_z(segs[:, 0]), cap_z(segs[:, 1])) + 0.05; nl = int(math.ceil(float(top.max()) / 0.2)) + 1
    lv = np.linspace(0, 1, nl)[None, :, None]                   # 줄 높이 비율
    P = np.zeros((len(segs), nl, 2, 3), np.float32)
    P[:, :, :, :2] = segs[:, None, :, :]; P[:, :, :, 2] = (lv * top[:, None, None])
    _, nb = tree.query(P.reshape(-1, 3), k=16, workers=-1)
    wc = np.median(csub[nb], axis=1).reshape(len(segs), nl, 2, 3)
    wc = (wc + np.roll(wc, 1, 1) + np.roll(wc, -1, 1)) / 3; wc[:, 0] = wc[:, 1]; wc[:, -1] = wc[:, -2]
    b0 = (np.arange(len(segs))[:, None] * nl * 2 + np.arange(nl - 1)[None, :] * 2).ravel()
    wf = np.vstack([np.c_[b0, b0 + 1, b0 + 3], np.c_[b0, b0 + 3, b0 + 2]])
    v = np.vstack([P.reshape(-1, 3), capv]); f = np.vstack([wf, capf + len(segs) * nl * 2])
    c = vtc.lin2srgb(np.vstack([wc.reshape(-1, 3), capc])).astype(np.float32)
    log(f"   배경막: 벽 조각 {len(segs)}개 × {nl - 1}줄 · 천장 덮개 {len(jj)}칸 (천장이 빈 곳 둘레만)")
    return v, f, c


# ───────────────────────── 전체
def run(job, out, only_backdrop=False, log=print, max_frames=500):
    os.makedirs(out, exist_ok=True); t_all = time.time()
    t0 = time.time(); G = vtc.read_prims(vtc.usd_path(job)); cam = vtc.cameras(job); tic("읽기", t0)
    V, F, C = G["Visual"]
    t0 = time.time(); c, n, ar = face_data(V, F); planes, th = find_planes(c, n, ar, log); tic("면 찾기", t0)
    res = dict(planes=len(planes))
    t0 = time.time(); bd = backdrop(G, planes, log); tic("배경막", t0)
    np.savez(os.path.join(out, "backdrop.npz"), v=bd[0], f=bd[1], c=bd[2])
    if only_backdrop:
        res["seconds"] = {k: round(v, 1) for k, v in T.items()}; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); return res
    # 사진 품질: 카메라가 빨리 돌 때 찍힌 것은 흐림 (odometry 로 각속도)
    rows = list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]
    od = np.array([[float(x) for x in r[:13]] for r in rows])
    q = od[:, 5:9]; dq = np.abs((q[1:] * q[:-1]).sum(1)).clip(0, 1); ang = 2 * np.arccos(dq) / np.maximum(np.diff(od[:, 0]), 1e-4)
    lin = np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / np.maximum(np.diff(od[:, 0]), 1e-4)
    ang = np.r_[ang, ang[-1]]; lin = np.r_[lin, lin[-1]]
    r = cam["row"]; cam["sharp"] = (1.0 / (1.0 + (ang[r] / 0.35) ** 2 + (lin[r] / 1.2) ** 2)).astype(np.float32).clip(0.15, 1)
    # Kf: 영상 프레임(1920×1440)을 텍스쳐에 펼 때의 내부 값. S2S_COLOR_FOCAL 이 있으면 fx · fy 에 그 배율 (vtc.color_K). 깊이를 읽는 view_pass 는 cam["K"] 그대로
    cam["Kf"] = vtc.color_K(od[r, 9:13]); cam["fxf"] = float(np.median(od[:, 9])) * vtc.color_focal()
    dc = {}
    def depth_cache(k):
        if k not in dc: dc[k] = vtc.read_depth(cam["depth"][k])
        return dc[k]
    scene = vtc.Scene(vtc.base_parts(G, ("Visual",)))
    vids = list(range(len(cam["ids"]))); small_cache = {}
    work = []
    # S2S_FLOOR_POSES=<npy>: 바닥에 사진을 펼 때만 쓰는 카메라 자세(맵 좌표, poses_override 와 같은 꼴 — pose_photo/solve.py 가 바닥 사진끼리 맞도록 푼 것).
    # 깊이 · 메쉬 · 다른 판은 원래 자세 그대로. 자세 자체를 이것으로 바꾸면 깊이가 벌어지지만(pose_photo/RESULT.md), 사진을 펴는 데만 쓰면 바닥 타일 줄이 이어진다.
    Tfloor = None
    if os.environ.get("S2S_FLOOR_POSES"):
        Tin = np.array(json.load(open(os.path.join(job, "build", "transform.json"), encoding="utf-8"))["T_input_to_scene"]); Tfloor = np.einsum("ij,njk->nik", Tin, np.load(os.environ["S2S_FLOOR_POSES"]))
    for p in planes:
        if p["kind"] == "horiz" and p["n"][2] > 0 and abs(p["d"]) > 0.15: continue
        if p["kind"] == "horiz" and p["n"][2] < 0 and -p["d"] < 1.9: continue
        t0 = time.time(); chs = chunks(p, c, n, ar); tic("면 찾기", t0)
        for ch in chs:
            t0 = time.time(); classify(p, ch, scene, planes); ch["fillc"] = fill_candidates(p, ch); tic("면 위 판정", t0)
            if ch["sup"].sum() * CELL * CELL < 0.8: continue
            if Tfloor is not None and p["kind"] == "horiz" and p["n"][2] > 0: ch["Tp"] = Tfloor
            t0 = time.time(); views, thr, seen, agree = view_pass(p, ch, cam, vids, depth_cache); tic("사진 견주기", t0)
            t0 = time.time(); decide_fill(p, ch, thr, seen, agree); clean_mask(ch, p["kind"]); select_views(p, ch, cam, views, small_cache); tic("사진 고르기", t0)
            work.append((p, ch))
    need = {}
    for p, ch in work:
        for k in ch["views"]: need[k] = need.get(k, 0) + int((ch["label"] == k).sum())
    held = set(k for p, ch in work for k, _ in ch["held"])
    if len(need) > max_frames:
        keep = set(sorted(need, key=lambda k: -need[k])[:max_frames]); log(f"   사진 {len(need)}장 중 많이 쓰는 {max_frames}장만 씀")
        need = {k: v for k, v in need.items() if k in keep}
    t0 = time.time(); fr = read_frames(cam["video"], [cam["row"][k] for k in set(need) | held]); tic("영상에서 사진 꺼내기", t0)
    photos = {k: fr[int(cam["row"][k])] for k in set(need) | held if int(cam["row"][k]) in fr}
    sheets = []; t0 = time.time(); drop = np.zeros(len(F), bool)
    for p, ch in work:
        bake(p, ch, cam, photos, small_cache)
        sm = sheet_mesh(p, ch)
        if sm is None: continue
        sheets.append(dict(v=sm[0], f=sm[1], uv=sm[2], tex=ch["tex"], kind=p["kind"], n=p["n"].tolist(), d=p["d"], area=float((ch["sup"] | (ch["fmode"] > 0)).sum() * CELL * CELL),
                           photo_frac=ch["photo_frac"], views=len(ch["views"]), offplane_m2=round(ch.get("offplane_cells", 0) * CELL * CELL, 2), tilted_skipped=ch.get("tilted", 0), tilt_m2=round(ch.get("tilt_cells", 0) * CELL * CELL, 2), aligned=len(ch.get("shifts", [])), shift_cm=round(float(np.mean(ch.get("shifts", [0]))) * CELL * 100, 1), reverted_m2=round(ch.get("reverted_m2", 0.0), 2), score=ch["score"], rolled_back=ch["rolled_back"], holes=ch["holes"],
                           fill_photo_m2=float((ch["fmode"] == 1).sum() * CELL * CELL), fill_color_m2=float((ch["fmode"] == 2).sum() * CELL * CELL)))
        # 판이 대신하는 원래 삼각형은 뺌 (판 가장자리 한 칸 안쪽만)
        e1, e2 = plane_axes(p); inner = ndi.binary_erosion(ch["geom"], iterations=1); g2 = CELL / 2
        off = c @ p["n"] - p["d"]; sel = np.nonzero(((n @ p["n"] > 0.5) & (np.abs(off) < BAND + 0.005)) | (np.abs(off) < 0.012))[0]
        i, j = np.floor((c[sel] @ e1 - ch["x0"]) / g2).astype(int), np.floor((c[sel] @ e2 - ch["y0"]) / g2).astype(int)
        ok = (i >= 0) & (i < inner.shape[1]) & (j >= 0) & (j < inner.shape[0])
        deep = ndi.binary_erosion(ch["geom"], iterations=8)        # 판 가장자리 8 cm 안쪽
        so = sel[ok]; jo, io = j[ok], i[ok]
        # 가장자리 띠에서는 판보다 위로 튀어나온 것만 뺌 — 판 밑의 면은 남겨서, 비스듬히 볼 때 판 가장자리 밑으로 틈이 보이지 않게
        drop[so[deep[jo, io] | (inner[jo, io] & (off[so] > OFF - 0.002))]] = True
    tic("굽기 · 판 만들기", t0)
    t0 = time.time()
    for k, s in enumerate(sheets):
        cv2.imwrite(os.path.join(out, f"sheet_{k:03d}.jpg"), s["tex"][:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90])
        np.savez(os.path.join(out, f"sheet_{k:03d}.npz"), v=s["v"], f=s["f"], uv=s["uv"])
    np.save(os.path.join(out, "visual_drop.npy"), drop); tic("쓰기", t0)
    res.update(sheets=[{k: v for k, v in s.items() if k not in ("v", "f", "uv", "tex")} for s in sheets], frames_used=len(need), frames_held=len(held),
               sheet_area_m2=round(sum(s["area"] for s in sheets), 1), visual_faces_removed=int(drop.sum()), visual_faces=int(len(F)),
               tex_bytes=int(sum(os.path.getsize(os.path.join(out, f"sheet_{k:03d}.jpg")) for k in range(len(sheets)))),
               sheet_tris=int(sum(len(s["f"]) for s in sheets)), keyframes=len(vids), wall_yaw_deg=round(math.degrees(th), 2),
               seconds={k: round(v, 1) for k, v in T.items()}, total_s=round(time.time() - t_all, 1))
    json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    return res

if __name__ == "__main__":
    r = run(sys.argv[1], sys.argv[2], only_backdrop="--only-backdrop" in sys.argv)
    print(json.dumps({k: v for k, v in r.items() if k != "sheets"}, ensure_ascii=False, indent=1))
    for s in r.get("sheets", []):
        print(f"  {s['kind']:5s} n={np.round(s['n'], 1).tolist()} d={s['d']:+.2f} 넓이 {s['area']:.1f} m² 사진 {100 * s['photo_frac']:.0f}% ({s['views']}장) 점수 {s['score']} {'되돌림' if s['rolled_back'] else ''} 채움 사진 {s['fill_photo_m2']:.2f} · 색 {s['fill_color_m2']:.2f}")
