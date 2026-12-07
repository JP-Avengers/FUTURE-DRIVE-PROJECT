"""벽과 바닥이 만나는 선을 곧게: 벽 평면과 바닥 평면이 만나는 선을 따라, 벽 쪽 띠(높이 H)와 바닥 쪽 띠(폭 Wd)를 평평하게 세움.
python vt_baseboard.py <작업> <vt 출력(바탕)> <새 출력> [--h=0.15] [--w=0.15] [--dry]
앞서 만든 vt_junctions.py 는 '벽 판과 바닥 판을 잇는' 식이라 0.22 m 만 이었다(벽 판은 가구 때문에 바닥에서 가운데값 1 m 떠서 끝남).
여기서는 판이 없어도 된다 — 남아 있는 원래 면에 그 평면의 벽(낮은 곳)과 바닥(벽 가까운 곳)이 보이는 구간이면 띠를 세운다.
조건(벽을 따라 2 cm 칸마다): 띠 자리의 40 % 넘게에 그 평면과 나란한 원래 면(4 cm 안) 또는 판이 있음 — 벽 쪽 · 바닥 쪽 둘 다. 구석에 물건(두 평면 어느 쪽에서도 5 cm 넘게 떨어진 면)이 없음. 30 cm 넘게 이어진 구간만.
색: 사진이 아니라 가장 가까운 스캔 정점의 색(걸레받이 색이 남음). 띠 자리의 원래 면(벽 · 바닥에 붙은 것과 구석의 둥근 살)은 지움. 결과는 정점 색 메쉬 extra_NNN.npz."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
os.environ.setdefault("S2S_LOCAL_PLANES", "2")
import numpy as np, vtc, vt
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; H, WD, DRY = opt("h", 0.15), opt("w", 0.15), "--dry" in sys.argv; t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); BIN, NEAR, OBJ, COV = 0.02, 0.04, 0.05, 0.40
planes, th = vt.find_planes(c, n, ar, lambda s: None); fl = [p for p in planes if p["kind"] == "horiz" and p["n"][2] > 0 and abs(p["d"]) < 0.3]
if not fl: print("바닥 평면이 없음"); sys.exit()
zf = float(max(fl, key=lambda p: p["area"])["d"]); z0 = zf + vt.OFF; up = np.array([0, 0, 1.0]); SP = [np.load(f_)["v"] for f_ in sorted(glob.glob(os.path.join(src, "sheet_*.npz")))]; SP = np.vstack(SP) if SP else np.zeros((0, 3))      # 판의 꼭짓점 (판이 이미 덮은 자리도 '있음'으로 셈)
live = ~drop; ev, ef, kill, stat, base = [], [], np.zeros(len(F), bool), [], 0; tree = cKDTree(V)
# 방의 벽에만: 조각 평면(책상 옆판 · 가구 면도 잡힘)은 빼고, 방 전체에서 넓게 잡힌 평면 가운데 그 방향에서 가장 바깥쪽(뒤에 다른 벽 평면이 없는 것)과 넓이 3 m² 넘는 것만.
# (처음에는 모든 벽 평면에 세웠더니 흰 책상 옆판 밑에 계단 모양이 생겼다)
gw = [p for p in planes if p["kind"] == "wall" and not p.get("local")]
for p in [p for p in gw if p["area"] >= 3.0 or not any(q is not p and float(q["n"] @ p["n"]) > 0.99 and q["d"] < p["d"] - 0.05 for q in gw)]:
    nw, dw = np.asarray(p["n"], float), float(p["d"]); ea = np.cross(up, nw); ea /= np.linalg.norm(ea); b = c @ nw - dw; a = c @ ea; zz = c[:, 2] - zf
    wallf = live & (n @ nw > 0.8) & (np.abs(b) < NEAR) & (zz > 0.02) & (zz < H); floorf = live & (n[:, 2] > 0.8) & (np.abs(zz) < NEAR) & (b > 0) & (b < WD)
    if ar[wallf].sum() < 0.03: continue
    a0 = a[wallf].min() - 0.1; nb = int((a[wallf].max() + 0.1 - a0) / BIN) + 1; ia = ((a - a0) / BIN).astype(int); inr = (ia >= 0) & (ia < nb)
    wc = np.bincount(ia[wallf & inr], weights=ar[wallf & inr], minlength=nb) / (BIN * (H - 0.02)); fc = np.bincount(ia[floorf & inr], weights=ar[floorf & inr], minlength=nb) / (BIN * WD)
    if len(SP):                                                   # 판이 덮은 자리
        sb, sa, sz = SP @ nw - dw, ((SP @ ea - a0) / BIN).astype(int), SP[:, 2] - zf; okb = (sa >= 0) & (sa < nb)
        ws = okb & (np.abs(sb - vt.OFF) < 0.02) & (sz < H + 0.05); fs = okb & (np.abs(sz - vt.OFF) < 0.02) & (sb > -0.02) & (sb < WD + 0.05); wc[np.unique(sa[ws])] = 1.0; fc[np.unique(sa[fs])] = 1.0
    wc = ndi.uniform_filter1d(np.minimum(wc, 1.0), 5); fc = ndi.uniform_filter1d(np.minimum(fc, 1.0), 5); ok = (wc >= COV) & (fc >= COV)
    corr = live & inr & (b > -0.03) & (b < WD) & (zz > -0.03) & (zz < H); objf = corr & (b > OBJ) & (zz > OBJ); bad = np.zeros(nb, bool); bad[ia[objf]] = True; ok &= ~ndi.binary_dilation(bad, iterations=3)
    lab, k = ndi.label(ok); L = 0
    for q in range(1, k + 1):
        bins = np.flatnonzero(lab == q)
        if len(bins) * BIN < 0.30: continue
        aa = a0 + np.arange(bins[0], bins[-1] + 2) * BIN; pt = lambda x, bb, z_: ea * x + nw * (bb + dw) + up * z_; rows = [(vt.OFF, z0 + H * t) for t in (1.0, 0.66, 0.33, 0.0)] + [(vt.OFF + WD * t, z0) for t in (0.33, 0.66, 1.0)]     # 벽 위 끝 → 모서리 선 → 바닥 끝
        grid = np.array([[pt(x, bb, z_) for x in aa] for bb, z_ in rows]); nr, nc = grid.shape[:2]; ev.append(grid.reshape(-1, 3)); idx = np.arange(nr * nc).reshape(nr, nc) + base; base += nr * nc
        for r in range(nr - 1):
            q0, q1, q2, q3 = idx[r, :-1].ravel(), idx[r, 1:].ravel(), idx[r + 1, 1:].ravel(), idx[r + 1, :-1].ravel(); ef.append(np.c_[q0, q2, q1]); ef.append(np.c_[q0, q3, q2])
        okb = np.zeros(nb, bool); okb[bins] = True; kill |= corr & okb[np.clip(ia, 0, nb - 1)] & (((np.abs(b) < NEAR) & (n @ nw > 0.5)) | ((np.abs(zz) < NEAR) & (n[:, 2] > 0.5)) | ((b < OBJ) & (zz < OBJ))); L += len(bins)
    if L: stat.append(dict(n=np.round(nw, 2).tolist(), d=round(dw, 2), length_m=round(L * BIN, 2)))
tot = round(sum(s_["length_m"] for s_ in stat), 2); print(f"벽 ↔ 바닥 선을 곧게 한 길이 {tot} m (벽 평면 {len(stat)}개) · 지운 면 {int(kill.sum())} · {time.time() - t0:.0f}초")
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev:
    ev = np.vstack(ev).astype(np.float32); probe = ev.copy(); np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=ev, f=np.vstack(ef).astype(np.int64), c=C[tree.query(probe)[1]].astype(np.float32)); np.save(os.path.join(out, "visual_drop.npy"), drop | kill)
res["baseboard"] = dict(length_m=tot, walls=stat, faces_removed=int(kill.sum()), h=H, w=WD, s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
