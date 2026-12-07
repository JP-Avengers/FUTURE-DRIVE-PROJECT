"""벽과 바닥이 만나는 선을 곧게 + 걸레받이를 곧은 띠로: 벽 평면과 바닥 평면이 만나는 선을 따라 벽 쪽 띠와 바닥 쪽 띠를 평평하게 세움.
python vt_baseboard.py <작업> <vt 출력(바탕)> <새 출력> [--w=0.10] [--dry] [--spots=<junction_views 의 자리 json>]
로봇 눈높이 그림(junction_views.py)으로 본 문제: 벽 밑의 검은 걸레받이가 번져 있고(위 끝이 물결, 아래 끝이 톱니) 바닥과의 사이가 찢어져 흰 틈이 보임.
만드는 것(벽을 따라 2 cm 칸마다):
 - 걸레받이가 있는 구간: 그 구간의 벽 면 색을 높이 1 cm 마다 모아, 밝기가 가장 크게 바뀌는 높이(3 ~ 14 cm, 밝기 차 0.08 넘을 때만)가 있으면 걸레받이 있는 구간.
   칸마다 둘레 14 cm 에서 걸레받이 높이 자리가 그 위보다 0.08 넘게 어둡지 않으면(문 아래 등) 그 칸은 뺌.
 - 걸레받이는 방 전체에서 높이 · 색이 하나: 높이 · 색 모두 사진 판(바닥까지 내려온 벽 판의 텍스쳐)에서 잼, 못 재면 스캔 값.
   높이는 판마다 아래가 검고 위가 흰 세로 줄의 단면에서 위 끝(어두운 값에서 밝은 값 쪽으로 1/4 넘는 곳), 색은 판마다 걸레받이 높이 자리의 어두운 절반의 가운데 색.
   (스캔 값은 11 ~ 12 cm · 올리브빛이었고, 실제 사진 + 깊이로 재면 약 10 cm · 검정 — 스캔은 구석에서 바닥 · 벽 색이 번져 있음)
 - 벽 쪽 띠: 바닥 ~ 걸레받이 높이는 걸레받이 색, 그 위 6 cm 는 벽 색. 경계는 꼭짓점을 두 겹으로 두어 번지지 않는 곧은 선.
 - 바닥 쪽 띠: 벽에서 w 까지 바닥 색 + 그 끝에서 바닥 2 cm 밑으로 내린 치마와 바닥 밑 15 cm 판(구석의 녹은 면을 지워 드러난 바닥 구멍으로 흰 바탕이 보이지 않게).
 벽 띠 · 바닥 띠의 색은 바로 옆에 지금 보이는 것(바탕 출력의 사진 판 또는 스캔 면)을 광선으로 읽은 색 — 벽 띠는 그 위 2 ~ 8 cm, 바닥 띠는 그 앞 2 ~ 6 cm. 22 cm 폭으로 고르게 함.
 띠의 깊이: 벽 판이 띠 자리를 덮고 그 판에 걸레받이가 검게 찍혀 있으면 판 1 mm 뒤(판의 사진이 보임), 판에 걸레받이가 밝게(안 찍히거나 낮게) 찍혀 있으면 판 2 mm 앞(이때 위 6 cm 벽 띠는 두지 않음), 판이 없으면 벽선 + 9 mm.
 같은 벽을 두 평면이 겹쳐 잡은 경우 먼저 세운 띠와 겹치는 칸은 뺌. 물건(의자 다리 · 모니터)으로만 끊긴 30 cm 이하의 틈은 이어서 세움(물건은 띠 앞에 그대로 보임).
조건: 띠 자리의 40 % 넘게에 그 평면과 나란한 원래 면(4 cm 안) 또는 판이 있음(벽 쪽 · 바닥 쪽 둘 다) · 구석에 물건(두 평면 어느 쪽에서도 5 cm 넘게 떨어진 면)이 없음 · 20 cm 넘게 이어진 구간.
방의 벽에만: 조각 평면(책상 옆판 · 가구 면)은 빼고, 방 전체에서 잡힌 평면 가운데 그 방향에서 가장 바깥쪽이거나 넓이 3 m² 넘는 것 (모든 벽 평면에 세웠더니 흰 책상 옆판 밑에 계단 모양이 생겼다).
띠 자리의 원래 면(벽 · 바닥에 붙은 것과 구석의 둥근 살)은 지움(띠 끝 1 cm 안쪽까지만). 결과는 정점 색 메쉬 extra_NNN.npz.
(앞서 만든 vt_junctions.py 는 '벽 판과 바닥 판을 잇는' 식이라 0.22 m 만 이었다 — 벽 판은 가구 때문에 바닥에서 가운데값 1 m 떠서 끝남.)"""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
os.environ.setdefault("S2S_LOCAL_PLANES", "2")
import numpy as np, vtc, vt
from scipy import ndimage as ndi
opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v); job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; WD, DRY = float(opt("w", 0.10)), "--dry" in sys.argv; t0 = time.time()
HE, BIN, NEAR, OBJ, COV, TOP, STEP, BACK, MINLEN = 0.15, 0.02, 0.04, 0.05, 0.40, 0.06, 0.08, 0.001, 0.20
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); CF = C[F].mean(1); LUM = CF @ [0.3, 0.6, 0.1]; drop = np.load(os.path.join(src, "visual_drop.npy"))
planes, th = vt.find_planes(c, n, ar, lambda s: None); fl = [p for p in planes if p["kind"] == "horiz" and p["n"][2] > 0 and abs(p["d"]) < 0.3]
if not fl: print("바닥 평면이 없음"); sys.exit()
zf = float(max(fl, key=lambda p: p["area"])["d"]); z0 = zf + vt.OFF - BACK; up = np.array([0, 0, 1.0]); SP = [np.load(f_)["v"] for f_ in sorted(glob.glob(os.path.join(src, "sheet_*.npz")))]; SP = np.vstack(SP) if SP else np.zeros((0, 3))
live = ~drop; ev, ef, ec, kill, stat, base, cen = [], [], [], np.zeros(len(F), bool), [], 0, []
spots = json.load(open(opt("spots", ""), encoding="utf-8"))["all"] if opt("spots", "") else []; seen = dict(n=0, built=0, no_baseboard=0, no_wall=0, no_floor=0, object=0, short=0)

def colmean(sel, ia, nb, size=11):
    """칸마다 그 종류 면의 색(넓이 가중, 둘레 size 칸을 고르게). 면이 없는 칸은 구간 전체의 색."""
    w = np.bincount(ia[sel], weights=ar[sel], minlength=nb); den = ndi.uniform_filter1d(w, size, mode="constant"); tot = max(float(ar[sel].sum()), 1e-9); out_ = np.zeros((nb, 3))
    for k in range(3):
        num = ndi.uniform_filter1d(np.bincount(ia[sel], weights=ar[sel] * CF[sel, k], minlength=nb), size, mode="constant"); out_[:, k] = np.where(den > 1e-6, num / np.maximum(den, 1e-9), float((ar[sel] * CF[sel, k]).sum()) / tot)
    return out_

gw = [p for p in planes if p["kind"] == "wall" and not p.get("local")]; WALLS = []
for p in [p for p in gw if p["area"] >= 3.0 or not any(q is not p and float(q["n"] @ p["n"]) > 0.99 and q["d"] < p["d"] - 0.05 for q in gw)]:      # 1) 구간 찾기 + 구간마다 걸레받이 높이 · 색 재기
    nw, dw = np.asarray(p["n"], float), float(p["d"]); ea = np.cross(up, nw); ea /= np.linalg.norm(ea); b = c @ nw - dw; a = c @ ea; zz = c[:, 2] - zf
    wide = (n @ nw > 0.8) & (np.abs(b) < 0.10) & (zz > 0.02) & (zz < 0.80)
    if ar[wide].sum() < 0.03: continue
    a0 = a[wide].min() - 0.1; nb = int((a[wide].max() + 0.1 - a0) / BIN) + 1; ia = np.clip(((a - a0) / BIN).astype(int), -1, nb); inr = (ia >= 0) & (ia < nb)
    # 벽이 실제로 서 있는 자리: 방 전체에서 잡은 평면에서 몇 cm 벗어난 구간이 있다(그런 곳은 벽 판도 조각 평면으로 따로 잡힘) → 칸마다 바닥 위 15 ~ 80 cm 의 벽 면이 평면에서 떨어진 거리(가운데값)를 재서 50 cm 폭으로 고르게 한 뒤 그만큼 옮겨서 봄
    up_ = wide & inr & (zz > 0.15); b0 = np.full(nb, np.nan); o_ = np.argsort(ia[up_], kind="stable"); ii_, bb_ = ia[up_][o_], b[up_][o_]; st_ = np.searchsorted(ii_, np.arange(nb + 1))
    for i_ in range(nb):
        if st_[i_ + 1] - st_[i_] >= 5: b0[i_] = np.median(bb_[st_[i_]:st_[i_ + 1]])
    if np.isfinite(b0).sum() < 5: continue
    b0 = np.interp(np.arange(nb), np.flatnonzero(np.isfinite(b0)), b0[np.isfinite(b0)]); b0 = ndi.uniform_filter1d(ndi.median_filter(b0, 25, mode="nearest"), 25, mode="nearest"); b = b - b0[np.clip(ia, 0, nb - 1)]
    wallf = live & (n @ nw > 0.8) & (np.abs(b) < NEAR) & (zz > 0.02) & (zz < HE); floorf = live & (n[:, 2] > 0.8) & (np.abs(zz) < NEAR) & (b > 0) & (b < 0.15)
    if ar[wallf].sum() < 0.03: continue
    wc = np.bincount(ia[wallf & inr], weights=ar[wallf & inr], minlength=nb) / (BIN * (HE - 0.02)); fc = np.bincount(ia[floorf & inr], weights=ar[floorf & inr], minlength=nb) / (BIN * 0.15)
    if len(SP):                                                   # 판이 덮은 자리
        sa, sz = ((SP @ ea - a0) / BIN).astype(int), SP[:, 2] - zf; okb = (sa >= 0) & (sa < nb); sb = SP @ nw - dw - b0[np.clip(sa, 0, nb - 1)]
        ws = okb & (np.abs(sb - vt.OFF) < 0.02) & (sz < HE + 0.05); fs = okb & (np.abs(sz - vt.OFF) < 0.02) & (sb > -0.02) & (sb < 0.20); wc[np.unique(sa[ws])] = 1.0; fc[np.unique(sa[fs])] = 1.0
    wc = ndi.uniform_filter1d(np.minimum(wc, 1.0), 5); fc = ndi.uniform_filter1d(np.minimum(fc, 1.0), 5)
    corr = live & inr & (b > -0.03) & (b < 0.15) & (zz > -0.03) & (zz < HE); objf = corr & (b > OBJ) & (zz > OBJ); bad = np.zeros(nb, bool); bad[ia[objf]] = True; bad = ndi.binary_dilation(bad, iterations=3)
    ok = (wc >= COV) & (fc >= COV) & ~bad; ok0 = ok.copy()
    gl, gk = ndi.label(~ok)                                       # 물건(의자 · 긴 의자 다리, 모니터) 때문에만 끊긴 30 cm 이하의 틈은 잇는다: 실제 사진에서 걸레받이는 다리 뒤로 이어지는데 띠가 토막 나 끝이 뚝 끊겨 보였다
    for g in range(1, gk + 1):
        gb = np.flatnonzero(gl == g)
        if len(gb) * BIN <= 0.30 and gb[0] > 0 and gb[-1] < nb - 1 and ok[gb[0] - 1] and ok[gb[-1] + 1] and (wc[gb] >= COV).all() and (fc[gb] >= COV).all(): ok[gb] = True
    lab, k = ndi.label(ok); ST = []
    wface = inr & (n @ nw > 0.5) & (np.abs(b) < 0.05) & (zz > 0.01) & (zz < 0.32); fface = inr & (n[:, 2] > 0.8) & (np.abs(zz) < NEAR) & (b > 0.04) & (b < 0.18)
    for q in range(1, k + 1):
        bins = np.flatnonzero(lab == q)
        if len(bins) * BIN < MINLEN: continue
        inb = (ia >= bins[0]) & (ia <= bins[-1]); s = wface & inb & ok0[np.clip(ia, 0, nb - 1)]      # 이은 틈(물건 자리)의 면은 높이 · 색 재기에 안 씀
        if ar[s].sum() < 0.01 or ar[fface & inb].sum() < 0.005: continue
        zi = (zz[s] / 0.01).astype(int); num = np.bincount(zi, weights=ar[s] * LUM[s], minlength=32)[:32]; den = np.bincount(zi, weights=ar[s], minlength=32)[:32]; prof = np.where(den > 1e-6, num / np.maximum(den, 1e-9), np.nan)
        best, hb = 0.0, None                                     # 걸레받이 위 끝: 아래 3 cm 와 위 3 cm 의 밝기 차가 가장 큰 높이
        for kk in range(3, 15):
            lo_, hi_ = prof[max(kk - 4, 1):kk - 1], prof[kk + 1:kk + 4]
            if np.isfinite(lo_).any() and np.isfinite(hi_).any() and abs(np.nanmean(hi_) - np.nanmean(lo_)) > best: best, hb = abs(float(np.nanmean(hi_) - np.nanmean(lo_))), kk * 0.01
        if best < STEP: hb = None
        sb_ = s & (zz > 0.03) & (zz < (hb or 0.0) - 0.03); ST.append(dict(bins=bins, inb=inb, s=s, hb=hb, col=(CF[sb_] * ar[sb_, None]).sum(0) / max(float(ar[sb_].sum()), 1e-9) if hb and sb_.any() else None))
    WALLS.append(dict(nw=nw, dw=dw, ea=ea, b0=b0, b=b, zz=zz, a0=a0, nb=nb, ia=ia, inr=inr, wc=wc, fc=fc, bad=bad, fface=fface, ST=ST))
# 2) 걸레받이는 방 전체에서 높이 · 색이 하나: 구간마다 잰 값의 (길이 가중) 가운데값을 방의 값으로 삼고, 구간 값이 그것과 3 cm 넘게 다르면 그 구간은 잘못 잰 것으로 보고 방의 값을 씀.
#    색도 방의 색에서 크게 벗어나지 않게(±0.06) — 구석의 번진 스캔 색(바닥 색이 섞인 갈색)이 그대로 띠가 되어 갈색 상자처럼 보였다. 걸레받이가 없는 구간(문 · 다른 재질)은 띠를 세우지 않음(벽 색 띠가 사진 판과 색이 달라 조각처럼 보였다).
hs = np.repeat([s_["hb"] for w in WALLS for s_ in w["ST"] if s_["hb"]], [len(s_["bins"]) for w in WALLS for s_ in w["ST"] if s_["hb"]]) if any(s_["hb"] for w in WALLS for s_ in w["ST"]) else np.zeros(0)
HB = float(np.median(hs)) if len(hs) else None; cs = [s_["col"] for w in WALLS for s_ in w["ST"] if s_["col"] is not None for _ in range(len(s_["bins"]))]; CB = np.median(np.array(cs), 0) if cs else None
# 걸레받이 색은 사진에서: 벽 판(사진 텍스쳐) 가운데 바닥까지 내려온 것의 걸레받이 높이 자리 색. 스캔 색은 바닥 · 벽 색이 번져 올리브빛(0.19, 0.17, 0.11)이었는데 실제 사진의 걸레받이는 검다(사진으로 재면 0.11, 0.09, 0.05).
# 판의 텍스쳐는 평면을 편 그림이라 uv 가 좌표의 일차식 → 꼭짓점으로 그 식을 맞춰 점의 색을 읽음. 걸레받이가 안 찍힌 판(가운데 밝기 0.3 넘음)은 뺌.
def photo_base():
    from PIL import Image
    rs = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); cc = []
    for i, s_ in enumerate(rs["sheets"]):
        if s_.get("kind") != "wall": continue
        d = np.load(os.path.join(src, f"sheet_{i:03d}.npz")); v, f_, uv = d["v"].astype(np.float64), d["f"], d["uv"].astype(np.float64)
        a_, b_, d_ = v[f_[:, 0]], v[f_[:, 1]], v[f_[:, 2]]; lowf = np.minimum(np.minimum(a_[:, 2], b_[:, 2]), d_[:, 2]) - zf < HB       # 판이 실제로 덮은 삼각형 위에서만 읽음 (안 덮인 자리의 텍스쳐는 메운 색)
        if lowf.sum() < 2: continue
        a_, b_, d_ = a_[lowf], b_[lowf], d_[lowf]; rng = np.random.default_rng(0); k_ = np.clip((np.linalg.norm(np.cross(b_ - a_, d_ - a_), axis=1) / 2 / 4e-4).astype(int), 1, 400); idx_ = np.repeat(np.arange(len(a_)), k_); r1, r2 = rng.random(len(idx_)), rng.random(len(idx_)); fl_ = r1 + r2 > 1; r1[fl_], r2[fl_] = 1 - r1[fl_], 1 - r2[fl_]
        pts = a_[idx_] + (b_ - a_)[idx_] * r1[:, None] + (d_ - a_)[idx_] * r2[:, None]; pts = pts[(pts[:, 2] - zf > 0.03) & (pts[:, 2] - zf < HB - 0.03)]
        if len(pts) < 30: continue
        im = np.asarray(Image.open(os.path.join(src, f"sheet_{i:03d}.jpg")).convert("RGB"), np.float32) / 255; Hh, Ww = im.shape[:2]; A = np.c_[v, np.ones(len(v))]; P = np.linalg.lstsq(A, uv, rcond=None)[0]
        q = np.c_[pts, np.ones(len(pts))] @ P; c_ = im[np.clip(((1 - q[:, 1]) * (Hh - 1)).round().astype(int), 0, Hh - 1), np.clip((q[:, 0] * (Ww - 1)).round().astype(int), 0, Ww - 1)]
        lu = c_ @ [0.3, 0.6, 0.1]
        if np.median(lu) < 0.3: cc.append((np.median(c_[lu <= np.median(lu)], 0), len(c_)))     # 판마다 어두운 절반의 가운데 색: 걸레받이와 바닥 · 벽이 섞인 화소는 밝아지기만 하므로 어두운 쪽이 걸레받이 색
    if not cc or sum(n_ for _, n_ in cc) < 300: return None
    cs_, ws_ = np.array([c for c, _ in cc]), np.array([n_ for _, n_ in cc], float); lu_ = cs_ @ [0.3, 0.6, 0.1]; o_ = np.argsort(lu_); cw_ = np.cumsum(ws_[o_]) / ws_.sum()
    k_ = o_[np.searchsorted(cw_, 0.5)]; print("걸레받이 색(판마다 어두운 절반):", len(cc), "장 · 밝기", np.round(np.sort(lu_), 2).tolist()); return cs_[k_]       # 판들의 (화소 수 가중) 가운데 밝기인 판의 색
# 걸레받이 높이도 사진 판에서: 스캔 색은 구석에서 번져 걸레받이가 실제보다 높게 재졌다(스캔 11 ~ 12 cm, 실제 사진 + 그 프레임의 깊이로 재면 약 10 cm).
# 바닥까지 내려온 벽 판에서 2 cm 마다 세로 줄의 밝기를 1 cm 높이마다 읽고, 아래(3 ~ 7 cm)가 어둡고 위(18 ~ 28 cm)가 밝은 줄만 모아 판마다 가운데 단면을 만든 뒤
# 3 cm 위로 처음 '어두운 값 + (밝은 값 - 어두운 값) × 0.25' 를 넘는 높이를 위 끝으로 봄(흐린 판은 경계가 위로 번져 있어 가운데 밝기로 재면 높게 나옴). 판들의 (줄 수 가중) 가운데값.
def photo_height():
    from PIL import Image
    rs = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); hh, ww = [], []; hz = np.arange(0.005, 0.30, 0.01)
    for i, s_ in enumerate(rs["sheets"]):
        if s_.get("kind") != "wall": continue
        d = np.load(os.path.join(src, f"sheet_{i:03d}.npz")); v, uv = d["v"].astype(np.float64), d["uv"].astype(np.float64); low = v[v[:, 2] - zf < 0.04]
        if len(low) < 2: continue
        c0_ = v.mean(0); ex = np.cross(up, np.linalg.svd(v - c0_)[2][2]); ex[2] = 0
        if np.linalg.norm(ex) < 0.5: continue
        ex /= np.linalg.norm(ex); xl = (low - c0_) @ ex; xs = np.arange(xl.min() + 0.02, xl.max() - 0.02, 0.02); xs = xs[np.abs(xs[:, None] - xl[None]).min(1) < 0.03]
        if len(xs) < 3: continue
        im = np.asarray(Image.open(os.path.join(src, f"sheet_{i:03d}.jpg")).convert("RGB"), np.float32) / 255; Hh, Ww = im.shape[:2]; P = np.linalg.lstsq(np.c_[v, np.ones(len(v))], uv, rcond=None)[0]
        pts = (c0_ * [1, 1, 0])[None, None] + ex[None, None] * xs[:, None, None] + up[None, None] * (zf + hz[None, :, None]); q = np.c_[pts.reshape(-1, 3), np.ones(pts.size // 3)] @ P
        lu = (im[np.clip(((1 - q[:, 1]) * (Hh - 1)).round().astype(int), 0, Hh - 1), np.clip((q[:, 0] * (Ww - 1)).round().astype(int), 0, Ww - 1)] @ [0.3, 0.6, 0.1]).reshape(len(xs), len(hz))
        g = (np.median(lu[:, 3:8], 1) < 0.25) & (np.median(lu[:, 18:28], 1) > 0.45)
        if g.sum() < 3: continue
        pr = np.median(lu[g], 0); lo, hi = np.median(pr[3:7]), np.median(pr[18:28]); up_ = np.flatnonzero((pr > lo + 0.25 * (hi - lo)) & (hz > 0.03))
        if len(up_): hh.append(hz[up_[0]] - 0.005); ww.append(int(g.sum()))
    if sum(ww) < 20: return None
    o_ = np.argsort(hh); cw_ = np.cumsum(np.array(ww, float)[o_]) / sum(ww); print("걸레받이 높이(판마다):", [f"{h_:.3f}×{w_}" for h_, w_ in zip(hh, ww)]); return float(np.array(hh)[o_][np.searchsorted(cw_, 0.5)])
HBP = photo_height() if HB is not None else None
if HBP is not None: print("걸레받이 높이: 스캔", HB, "→ 사진", round(HBP, 3)); HB = round(HBP, 3)
CBP = photo_base() if HB is not None else None
if CBP is not None: print("걸레받이 색: 스캔", np.round(CB, 2).tolist(), "→ 사진", np.round(CBP, 2).tolist()); CB = CBP
# 벽 띠(걸레받이 위 6 cm) · 바닥 띠의 색은 바로 옆에 지금 보이는 것(사진 판 또는 스캔 면)의 색: 스캔 색을 그대로 쓰니 옆 사진 판보다 밝아 네모난 조각으로 보였다.
# 바탕 출력의 장면에서 벽 띠 바로 위(2 ~ 8 cm 위)는 벽 앞 4 cm 에서 벽 쪽으로, 바닥 띠 바로 앞(2 ~ 6 cm 앞)은 바닥 위 5 cm 에서 아래로 광선을 쏴서 맞은 색. 9 cm 안에서 안 맞으면 버림.
import cmpv
SC = cmpv.scenes(job, src)[2] if HB is not None else None; DONE = []; nfront = nhid = ncol = 0
def rays(P, d, tmax):
    """P (칸, k, 3) 에서 d 쪽으로 광선 → 거리 · 맞은 것이 판인가 · 색 (각 (칸, k)), tmax 안에서 안 맞으면 거리 nan"""
    nc_, k_ = P.shape[:2]; t, pid, buv = SC.cast(P.reshape(-1, 3).astype(np.float32), np.ascontiguousarray(np.broadcast_to(np.asarray(d, np.float32), (nc_ * k_, 3)))); ok = np.isfinite(t) & (t < tmax)
    img, _ = SC.shade(np.where(ok, t, np.inf), pid, buv); tx = np.where(ok, SC.TX[np.where(ok, pid, 0)], -1)
    return np.where(ok, t, np.nan).reshape(nc_, k_), (tx >= 0).reshape(nc_, k_), img.reshape(nc_, k_, 3)
def nbcol(P, d, tmax):
    t, _, img = rays(P, d, tmax); ok = np.isfinite(t); nc_ = len(t)
    if not ok.any(): return None
    m = np.full((nc_, 3), np.nan)
    for i in range(nc_):
        if ok[i].any(): m[i] = np.median(img[i][ok[i]], 0)
    g = np.isfinite(m[:, 0])
    for k in range(3): m[:, k] = ndi.uniform_filter1d(ndi.median_filter(np.interp(np.arange(nc_), np.flatnonzero(g), m[g, k]), 5, mode="nearest"), 11, mode="nearest")      # 22 cm 폭으로 고르게
    return m
def lumbins(m, nb, ia):
    num = ndi.uniform_filter1d(np.bincount(ia[m], weights=ar[m] * LUM[m], minlength=nb)[:nb], 7); den = ndi.uniform_filter1d(np.bincount(ia[m], weights=ar[m], minlength=nb)[:nb], 7); return np.where(den > 1e-5, num / np.maximum(den, 1e-9), np.nan)
for w in WALLS:
    nw, dw, ea, b, zz, a0, nb, ia, inr = (w[k_] for k_ in ("nw", "dw", "ea", "b", "zz", "a0", "nb", "ia", "inr")); built = np.zeros(nb, bool); L = 0
    for s_ in w["ST"]:
        if not s_["hb"] or HB is None: continue
        s, hb = s_["s"], HB; Ht = hb + TOP
        # 칸마다 걸레받이가 정말 있나: 둘레 14 cm 의 벽 면 밝기가 걸레받이 높이에서 그 위보다 STEP 넘게 어두워야 함 (문 아래에는 걸레받이가 없는데 구간이 문을 가로질렀다). 재지 못한 칸은 있다고 봄.
        ll, lh = lumbins(s & inr & (zz > 0.03) & (zz < hb - 0.03), nb, ia), lumbins(s & inr & (zz > hb + 0.03) & (zz < hb + 0.15), nb, ia); pres = ~(np.isfinite(ll) & np.isfinite(lh)) | (lh - ll > STEP)
        # 같은 벽을 두 평면이 겹쳐 잡은 경우(방향이 같고 실제 벽 자리가 6 cm 안) 먼저 세운 띠와 겹치는 칸은 뺌 — 0.8 m 가 두 번 세워져 있었다.
        bins0 = s_["bins"]; ac, off = a0 + (bins0 + 0.5) * BIN, dw + w["b0"][bins0]; dup = np.zeros(len(bins0), bool)
        for D in DONE:
            if float(D[0] @ nw) > 0.99: dup |= (ac >= D[1]) & (ac <= D[2]) & (np.abs(off - D[3]) < 0.06)
        lab_, k2 = ndi.label(pres[bins0] & ~dup)
        for q in range(1, k2 + 1):
            bins = bins0[lab_ == q]
            if len(bins) * BIN < MINLEN: continue
            inb = (ia >= bins[0]) & (ia <= bins[-1])
            cols = np.arange(bins[0], bins[-1] + 2); aa = a0 + cols * BIN; cix = np.clip(cols, bins[0], bins[-1]); b0c = w["b0"][cix]; pt = lambda bb, z_: ea[None] * aa[:, None] + nw[None] * (b0c + bb + dw)[:, None] + np.broadcast_to(z_, aa.shape)[:, None] * up[None]; xw = vt.OFF - BACK
            # 띠를 세울 깊이: 벽 판(사진)이 벽선보다 앞에서 바닥까지 내려와 있는데 그 판의 걸레받이 높이 색이 밝으면(사진 판에 걸레받이가 안 찍힘 — 실제로는 검은 걸레받이가 있음) 띠를 그 판 2 mm 앞에 세움.
            # 판이 걸레받이를 어둡게 보이면 판이 그대로 보이게 판 1 mm 뒤. 판이 없으면 벽선 + OFF - 1 mm. (판 뒤에 숨은 띠 앞의 스캔 면만 지워져 걸레받이가 사라진 자리가 있었다)
            tb, sh, cb_ = rays(np.stack([pt(0.15, z0 + dz) for dz in (0.03, 0.05, 0.07, hb - 0.015)], 1), -nw, 0.21); bo = 0.15 - tb; isht = sh & (bo > -0.06) & (bo < 0.08)
            lum_ = np.where(isht, cb_ @ np.array([0.3, 0.6, 0.1]), np.nan); fs = isht.sum(1) >= 2; bos = np.where(fs, np.nanmedian(np.where(isht, bo, np.nan), 1), np.nan)
            light = fs & (np.nanmax(np.where(isht, lum_, np.nan), 1) > max(0.21, 1.6 * float(CB @ [0.3, 0.6, 0.1])))      # 판의 걸레받이 자리(3 cm ~ 위 끝 1.5 cm 아래) 어디든 걸레받이 색보다 뚜렷이 밝음 — 가운데값 0.3 으로 두었더니 회색 0.27 인 판, 걸레받이가 7 cm 로 낮게 찍힌 판을 '찍힘' 으로 봐 띠가 토막 났다
            xo = np.where(light, bos + 0.002, np.where(fs, np.minimum(xw, bos - 0.001), xw)); xo = ndi.median_filter(np.nan_to_num(xo, nan=xw), 5, mode="nearest")
            cw = nbcol(np.stack([pt(0.10, z0 + Ht + dz) for dz in (0.02, 0.04, 0.06, 0.08)], 1), -nw, 0.16); cfl = nbcol(np.stack([pt(xw + WD + dx, z0 + 0.05) for dx in (0.02, 0.04, 0.06)], 1), -up, 0.09)
            cw = cw if cw is not None else colmean(s & (zz > hb + 0.04) & (zz < Ht + 0.14), ia, nb)[cix]; cfl = cfl if cfl is not None else colmean(w["fface"] & inb, ia, nb)[cix]
            cbb = np.tile(CB, (len(cols), 1)) if CBP is not None else np.clip(colmean(s & (zz > 0.03) & (zz < hb - 0.03), ia, nb), CB - 0.04, CB + 0.04)[cix]
            nfront += int(light.sum()); nhid += int((fs & ~light).sum()); ncol += len(cols)
            # 판 앞에 세운 칸은 위 6 cm 벽 띠를 두지 않음(판의 사진이 그대로 보이게 — 벽 띠의 고른 색이 판 위에 네모로 떠 보였다). 판 앞 띠의 위 끝은 판 2 mm 앞이라 판 뒤의 스캔 면은 어차피 안 보임.
            Htc = np.where(ndi.binary_dilation(light, iterations=1), hb + 0.002, Ht); zb = zf - 0.02
            # 바닥 띠 끝에서 아래로 내린 치마 + 바닥 2 cm 밑 15 cm 판(바닥 색 — 4 mm 밑에 두었더니 처진 스캔 바닥 위로 올라와 밝은 네모가 보였다): 구석의 녹은 면을 지우자 그 앞 바닥의 구멍(스캔이 덜 된 긴 의자 밑 등)으로 흰 바탕이 보였다. 바닥 면 · 바닥 판보다 아래라 구멍이 없으면 안 보임.
            rows = [(pt(xo, z0 + Htc), cw), (pt(xo, z0 + hb), cw), (pt(xo, z0 + hb), cbb), (pt(xo, z0), cbb), (pt(xo, z0), cfl), (pt(xw + WD, z0), cfl),
                    (pt(xw + WD, z0), cfl), (pt(xw + WD, zb), cfl), (pt(xw + WD, zb), cfl), (pt(xw + WD + 0.15, zb), cfl)]
            nc = len(aa); idx = np.arange(len(rows) * nc).reshape(len(rows), nc) + base; base += len(rows) * nc; ev.append(np.vstack([r_[0] for r_ in rows])); ec.append(np.vstack([r_[1] for r_ in rows]))
            for r in range(0, len(rows) - 1, 2):                    # 줄 둘씩 한 띠 (띠 사이는 같은 자리의 꼭짓점 두 겹 → 색이 번지지 않음)
                q0, q1, q2, q3 = idx[r, :-1], idx[r, 1:], idx[r + 1, 1:], idx[r + 1, :-1]; ef.append(np.c_[q0, q2, q1]); ef.append(np.c_[q0, q3, q2])
            okb = np.zeros(nb + 2, bool); okb[bins] = True; okf = okb[np.clip(ia, 0, nb)] & inr
            # 벽 면은 가운데가 띠 위 끝보다 1 cm 아래, 바닥 면은 띠 끝보다 1 cm 안쪽인 것까지만 지움 (띠 끝 넘어까지 지웠더니 띠 둘레에 흰 틈이 났다)
            kill |= live & okf & (b > -0.03) & (zz > -0.03) & (((np.abs(b) < NEAR) & (n @ nw > 0.5) & (zz < Ht - 0.01)) | ((np.abs(zz) < NEAR) & (n[:, 2] > 0.5) & (b < WD - 0.01)) | ((b < OBJ) & (zz < OBJ)))
            DONE.append((nw, aa[0], aa[-1], float(np.median(dw + w["b0"][bins]))))
            built[bins] = True; L += len(bins); cen.append(dict(center=np.round(ea * (a0 + (bins[0] + bins[-1] + 1) / 2 * BIN) + nw * (w['b0'][bins[len(bins) // 2]] + dw) + up * (zf + 0.06), 3).tolist(), normal=np.round(nw, 3).tolist(), length_m=round(len(bins) * BIN, 2)))
    if L: stat.append(dict(n=np.round(nw, 2).tolist(), d=round(dw, 2), length_m=round(L * BIN, 2)))
    for s_ in spots:                                             # 로봇 눈높이에서 보이는 자리 가운데 얼마나 덮었나 · 못 덮은 까닭
        if float(np.dot(s_["n"], nw)) < 0.999 or abs(float(np.dot(s_["pt"], nw)) - dw) > 0.005: continue
        i = int((float(np.dot(s_["pt"], ea)) - a0) / BIN); seen["n"] += 1; nob = any(i >= t_["bins"][0] and i <= t_["bins"][-1] and not t_["hb"] for t_ in w["ST"])
        if 0 <= i < nb and built[i]: seen["built"] += 1
        elif nob: seen["no_baseboard"] += 1
        elif not (0 <= i < nb) or w["wc"][i] < COV:
            seen["no_wall"] += 1
            if 0 <= i < nb and "--why" in sys.argv:
                m_ = live & (ia == i) & (zz > 0.02) & (zz < 0.45); print("   벽 없음:", np.round(nw, 2).tolist(), f"자리 {i} · 벽 쪽 덮임 {w['wc'][i]:.2f} · 바닥 쪽 {w['fc'][i]:.2f} · 15cm 아래 나란한 면 {ar[m_ & (zz < HE) & (n @ nw > 0.8) & (np.abs(b) < 0.04)].sum() / (BIN * 0.13):.2f} · 느슨하게(0.5, 8cm) {ar[m_ & (zz < HE) & (n @ nw > 0.5) & (np.abs(b) < 0.08)].sum() / (BIN * 0.13):.2f} · 15~45cm {ar[m_ & (zz > HE) & (n @ nw > 0.8) & (np.abs(b) < 0.04)].sum() / (BIN * 0.30):.2f} · 가구 {ar[m_ & (b > 0.08)].sum() / (BIN * 0.43):.2f}")
        elif w["fc"][i] < COV: seen["no_floor"] += 1
        elif w["bad"][i]: seen["object"] += 1
        else: seen["short"] += 1
print(f"띠 칸 {ncol} · 걸레받이가 안 찍힌 판 앞에 세움 {nfront} · 걸레받이가 찍힌 판 뒤(판이 보임) {nhid}")
tot = round(sum(s_["length_m"] for s_ in stat), 2); print(f"벽 ↔ 바닥 띠 {tot} m (벽 평면 {len(stat)}개) · 걸레받이 높이 {None if HB is None else round(100 * HB)} cm · 색 {None if CB is None else np.round(CB, 2).tolist()} · 지운 면 {int(kill.sum())} · {time.time() - t0:.0f}초"); [print("  ", s_) for s_ in stat]
if spots: print("로봇 눈높이에서 보이는 자리:", seen)
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev:
    np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32)); np.save(os.path.join(out, "visual_drop.npy"), drop | kill)
res["baseboard"] = dict(length_m=tot, height_m=HB, color=None if CB is None else np.round(CB, 3).tolist(), stretches=cen, walls=stat, faces_removed=int(kill.sum()), w=WD, seen=seen if spots else None, s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
