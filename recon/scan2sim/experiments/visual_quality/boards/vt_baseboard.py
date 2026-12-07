"""벽과 바닥이 만나는 선을 곧게 + 걸레받이를 곧은 띠로: 벽 평면과 바닥 평면이 만나는 선을 따라 벽 쪽 띠와 바닥 쪽 띠를 평평하게 세움.
python vt_baseboard.py <작업> <vt 출력(바탕)> <새 출력> [--w=0.10] [--dry] [--spots=<junction_views 의 자리 json>]
로봇 눈높이 그림(junction_views.py)으로 본 문제: 벽 밑의 검은 걸레받이가 번져 있고(위 끝이 물결, 아래 끝이 톱니) 바닥과의 사이가 찢어져 흰 틈이 보임.
만드는 것(벽을 따라 2 cm 칸마다):
 - 걸레받이 높이: 그 구간의 벽 면 색을 높이 1 cm 마다 모아, 밝기가 가장 크게 바뀌는 높이(3 ~ 14 cm, 밝기 차 0.08 넘을 때만). 없으면 걸레받이 없는 벽.
 - 걸레받이는 방 전체에서 높이 · 색이 하나라고 봄: 구간마다 잰 값의 가운데값이 방의 값. 걸레받이가 안 보이는 구간(문 등)에는 띠를 세우지 않음.
 - 벽 쪽 띠: 바닥 ~ 걸레받이 높이는 걸레받이 색, 그 위 6 cm 는 벽 색. 경계는 꼭짓점을 두 겹으로 두어 번지지 않는 곧은 선.
 - 바닥 쪽 띠: 벽에서 w 까지 바닥 색.
 색은 사진이 아니라 스캔 색이고, 종류를 섞지 않음: 걸레받이 색은 걸레받이 한가운데 높이(위아래 3 cm 는 뺌 — 바닥 · 벽 색이 번져 있음)의 벽 면에서만, 벽 색은 그 위의 벽 면에서만, 바닥 색은 벽에서 4 cm 넘게 떨어진 바닥 면에서만(구석의 둥근 살은 색이 섞여 있어 안 씀). 칸마다 둘레 10 cm 를 고르게 함.
 띠는 판보다 1 mm 뒤에 둠 → 사진 판이 이미 덮은 자리는 판이 그대로 보임.
조건: 띠 자리의 40 % 넘게에 그 평면과 나란한 원래 면(4 cm 안) 또는 판이 있음(벽 쪽 · 바닥 쪽 둘 다) · 구석에 물건(두 평면 어느 쪽에서도 5 cm 넘게 떨어진 면)이 없음 · 20 cm 넘게 이어진 구간.
방의 벽에만: 조각 평면(책상 옆판 · 가구 면)은 빼고, 방 전체에서 잡힌 평면 가운데 그 방향에서 가장 바깥쪽이거나 넓이 3 m² 넘는 것 (모든 벽 평면에 세웠더니 흰 책상 옆판 밑에 계단 모양이 생겼다).
띠 자리의 원래 면(벽 · 바닥에 붙은 것과 구석의 둥근 살)은 지움. 결과는 정점 색 메쉬 extra_NNN.npz.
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
live = ~drop; ev, ef, ec, kill, stat, base = [], [], [], np.zeros(len(F), bool), [], 0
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
    ok = (wc >= COV) & (fc >= COV) & ~bad; lab, k = ndi.label(ok); ST = []
    wface = inr & (n @ nw > 0.5) & (np.abs(b) < 0.05) & (zz > 0.01) & (zz < 0.32); fface = inr & (n[:, 2] > 0.8) & (np.abs(zz) < NEAR) & (b > 0.04) & (b < 0.18)
    for q in range(1, k + 1):
        bins = np.flatnonzero(lab == q)
        if len(bins) * BIN < MINLEN: continue
        inb = (ia >= bins[0]) & (ia <= bins[-1]); s = wface & inb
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
for w in WALLS:
    nw, dw, ea, b, zz, a0, nb, ia, inr = (w[k_] for k_ in ("nw", "dw", "ea", "b", "zz", "a0", "nb", "ia", "inr")); built = np.zeros(nb, bool); L = 0
    for s_ in w["ST"]:
        if not s_["hb"] or HB is None: continue
        bins, inb, s, hb = s_["bins"], s_["inb"], s_["s"], HB; Ht = hb + TOP
        cw = colmean(s & (zz > hb + 0.04) & (zz < Ht + 0.14), ia, nb); cfl = colmean(w["fface"] & inb, ia, nb); cbb = np.clip(colmean(s & (zz > 0.03) & (zz < hb - 0.03), ia, nb), CB - 0.04, CB + 0.04)
        cols = np.arange(bins[0], bins[-1] + 2); aa = a0 + cols * BIN; cix = np.clip(cols, bins[0], bins[-1]); b0c = w["b0"][cix]; pt = lambda bb, z_: ea[None] * aa[:, None] + nw[None] * (b0c + bb + dw)[:, None] + (up * z_)[None]; xw = vt.OFF - BACK
        rows = [(pt(xw, z0 + Ht), cw), (pt(xw, z0 + hb), cw), (pt(xw, z0 + hb), cbb), (pt(xw, z0), cbb), (pt(xw, z0), cfl), (pt(xw + WD, z0), cfl)]
        nc = len(aa); idx = np.arange(len(rows) * nc).reshape(len(rows), nc) + base; base += len(rows) * nc; ev.append(np.vstack([r_[0] for r_ in rows])); ec.append(np.vstack([r_[1][cix] for r_ in rows]))
        for r in range(0, len(rows) - 1, 2):                    # 줄 둘씩 한 띠 (띠 사이는 같은 자리의 꼭짓점 두 겹 → 색이 번지지 않음)
            q0, q1, q2, q3 = idx[r, :-1], idx[r, 1:], idx[r + 1, 1:], idx[r + 1, :-1]; ef.append(np.c_[q0, q2, q1]); ef.append(np.c_[q0, q3, q2])
        okb = np.zeros(nb + 2, bool); okb[bins] = True; okf = okb[np.clip(ia, 0, nb)] & inr
        kill |= live & okf & (b > -0.03) & (zz > -0.03) & (((np.abs(b) < NEAR) & (n @ nw > 0.5) & (zz < Ht + 0.01)) | ((np.abs(zz) < NEAR) & (n[:, 2] > 0.5) & (b < WD)) | ((b < OBJ) & (zz < OBJ)))
        built[bins] = True; L += len(bins)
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
tot = round(sum(s_["length_m"] for s_ in stat), 2); print(f"벽 ↔ 바닥 띠 {tot} m (벽 평면 {len(stat)}개) · 걸레받이 높이 {None if HB is None else round(100 * HB)} cm · 색 {None if CB is None else np.round(CB, 2).tolist()} · 지운 면 {int(kill.sum())} · {time.time() - t0:.0f}초"); [print("  ", s_) for s_ in stat]
if spots: print("로봇 눈높이에서 보이는 자리:", seen)
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev:
    np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32)); np.save(os.path.join(out, "visual_drop.npy"), drop | kill)
res["baseboard"] = dict(length_m=tot, height_m=HB, walls=stat, faces_removed=int(kill.sum()), w=WD, seen=seen if spots else None, s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
