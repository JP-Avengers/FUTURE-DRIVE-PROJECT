"""책상 밑의 세로 판(옆판 · 뒷판 · 서랍장 옆면)을 곧은 판으로: 찢어지고 구멍 난 원래 면을 두께 있는 직사각형 판으로 바꿈.
python vt_deskpanels.py <작업> <vt 출력(바탕)> <새 출력> [--dry]
로봇 눈높이 그림에서 본 문제: 책상 윗판은 곧은 판이 됐지만 그 밑의 흰 옆판 · 뒷판은 원래 면 그대로라 가장자리가 톱니이고 구멍이 있음.
찾는 법: 이미 만든 책상 윗판(desk 판 · 누운 panel 판)마다 그 직사각형의 두 방향을 씀 — 책상 밑의 세로 판은 윗판의 변과 나란하다.
 윗판 밑(바닥 3 cm 위 ~ 윗판 3 cm 아래), 윗판 둘레 6 cm 안의 원래 면 가운데 그 방향을 보는 면을 방향에 따라 1 cm 칸으로 쌓아, 넓이가 몰린 자리 = 판.
 판을 따라가는 쪽은 윗판 밖 1 m 까지 봄(여러 책상에 걸친 긴 뒷판). 벽 판과 같은 자리(8 cm 안)는 벽이므로 뺌.
 실제 사진과 견줘 고친 것: ① 의자 등받이가 판으로 바뀜 → 바닥까지 닿는 판(옆판)이거나 폭 0.9 m 넘고 빈틈 없는 판(뒷판)만 받음 ② 윗판 위의 파란 가림판을 흰 판으로 덮음 → 윗판 밑까지만 만들고 그 위는 그대로 둠.
 조건: 폭 25 cm · 높이 35 cm 넘음 · 위 끝이 윗판에서 10 cm 안(윗판에 붙은 판 — 책상 밑의 본체 · 상자는 낮아서 빠짐) · 그 직사각형의 절반 넘게 면이 있음.
만드는 것: 두께 있는 상자(양쪽 큰 면은 2 cm 격자 + 가까운 원래 면 8개의 평균 색 = 스캔 색, 모서리 면은 평균 색). 위는 윗판 밑까지, 아래는 바닥에서 8 cm 안이면 바닥까지.
지우는 것: 꼭짓점 셋이 모두 판 자리(앞뒤 3 cm)에 든 원래 면 가운데 판과 나란한 면과 판 속에 든 면만(끝에 걸친 면을 지우면 톱니가 됨). 옆에 붙은 물건의 면은 남김(책장 때와 같은 규칙). 결과는 정점 색 메쉬 extra_NNN.npz."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DRY = "--dry" in sys.argv; t0 = time.time(); AMIN, WMIN, HMIN, FILL, CELL = 0.10, 0.25, 0.35, 0.50, 0.02
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); CF = C[F].mean(1); drop = np.load(os.path.join(src, "visual_drop.npy")); live = ~drop; res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8"))
fl = [s for s in res["sheets"] if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]; zf = float(fl[0]["d"]) if fl else float(np.percentile(V[:, 2], 1)); zz = c[:, 2] - zf
ev, ef, ec, base, kill, made, skipped = [], [], [], 0, np.zeros(len(F), bool), [], []

def near_wall(pt, ax3, tol):
    """pt 가 벽 판(kind wall) 위인가: 그 판과 나란하고 tol 안이며, 그 판이 실제로 덮은 범위(꼭짓점 상자 + 20 cm) 안일 때만 (끝없는 평면으로 보면 작은 벽 조각 판의 연장선 위에 있는 가구 판까지 벽이 됨)"""
    for wi, w_ in enumerate(res["sheets"]):
        if w_.get("kind") != "wall" or abs(float(np.dot(w_["n"], ax3))) < 0.95 or abs(float(np.dot(w_["n"], pt)) - w_["d"]) > tol: continue
        if wi not in WBOX: wv = np.load(os.path.join(src, f"sheet_{wi:03d}.npz"))["v"]; WBOX[wi] = (wv.min(0) - 0.2, wv.max(0) + 0.2)
        if (pt > WBOX[wi][0]).all() and (pt < WBOX[wi][1]).all(): return True
    return False
WBOX = {}
def quad_grid(org, o, ax, tx, t0_, t1_, z0_, z1_, col):
    """축 ax 방향 o 자리의, (tx, z) 로 펼친 직사각형 면 (2 cm 격자). col(점들) → 색"""
    global base
    ts, zs = np.linspace(t0_, t1_, max(2, int((t1_ - t0_) / CELL) + 1)), np.linspace(z0_, z1_, max(2, int((z1_ - z0_) / CELL) + 1)); T_, Z_ = np.meshgrid(ts, zs); P = org[None] + ax[None] * o + tx[None] * T_.reshape(-1, 1) + np.array([0, 0, 1.0])[None] * Z_.reshape(-1, 1)
    idx = np.arange(P.shape[0]).reshape(len(zs), len(ts)) + base; base += P.shape[0]; q0, q1, q2, q3 = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, 1:].ravel(), idx[1:, :-1].ravel()
    ev.append(P); ec.append(col(P)); ef.append(np.c_[q0, q1, q2]); ef.append(np.c_[q0, q2, q3])

tops = [i for i, s in enumerate(res["sheets"]) if s.get("kind") == "desk" or (s.get("kind") == "panel" and s.get("lying"))]
for ti in tops:
    tv = np.load(os.path.join(src, f"sheet_{ti:03d}.npz"))["v"].astype(np.float64); zt = float(tv[:, 2].max()) - zf; (cx, cy), (w_, h_), ang = cv2.minAreaRect(tv[:, :2].astype(np.float32)); a_ = np.radians(ang)
    u, v = np.array([np.cos(a_), np.sin(a_), 0.0]), np.array([-np.sin(a_), np.cos(a_), 0.0]); hu, hv = w_ / 2, h_ / 2; rel = c - np.array([cx, cy, 0.0]); pu, pv = rel @ u, rel @ v
    if zt < 0.45 or zt > 1.1: continue
    for ax, tx, po, pt, ho, ht in ((u, v, pu, pv, hu, hv), (v, u, pv, pu, hv, hu)):
        # 판은 윗판 밖으로 이어질 수 있다(여러 책상에 걸친 긴 뒷판 · 윗판 위로 올라온 가림판): 판에 수직인 쪽만 윗판 둘레 6 cm 로 묶고, 판을 따라가는 쪽은 1 m 밖까지 · 위로는 윗판 위 0.9 m 까지 봄.
        # (처음에는 윗판 밑 · 윗판 안쪽만 봤더니 판이 그 경계에서 잘려, 남은 원래 면과의 사이가 톱니가 됐다)
        ht0, ht = ht, ht + 1.0; under = live & ~kill & (zz > 0.03) & (zz < zt - 0.03) & (np.abs(po) < ho + 0.06) & (np.abs(pt) < ht + 0.06) & (np.abs(n[:, 2]) < 0.4); al = under & (np.abs(n @ ax) > 0.85)
        if ar[al].sum() < AMIN: continue
        nb = int(2 * (ho + 0.06) / 0.01) + 1; ib = np.clip(((po[al] + ho + 0.06) / 0.01).astype(int), 0, nb - 1); hist = ndi.uniform_filter1d(np.bincount(ib, weights=ar[al], minlength=nb), 3, mode="constant") * 3; taken = np.zeros(nb, bool)
        for pk in np.argsort(-hist):
            if hist[pk] < AMIN: break
            if taken[max(pk - 4, 0):pk + 5].any(): continue
            taken[max(pk - 4, 0):pk + 5] = True; oc = pk * 0.01 - ho - 0.06 + 0.005; sel = al & (np.abs(po - oc) < 0.035); info = dict(desk_sheet=ti, axis="u" if ax is u else "v", offset=round(float(oc), 2), area=round(float(ar[sel].sum()), 2))
            # 판이 덮은 자리: (가로, 높이) 2 cm 칸에 넓이를 쌓아 30 % 넘게 찬 칸
            nt, nz = int(2 * (ht + 0.06) / CELL) + 1, int(zt / CELL) + 1; it, iz = np.clip(((pt[sel] + ht + 0.06) / CELL).astype(int), 0, nt - 1), np.clip((zz[sel] / CELL).astype(int), 0, nz - 1)
            occ = np.zeros((nz, nt)); np.add.at(occ, (iz, it), ar[sel]); occ = ndi.binary_closing(occ > 0.3 * CELL * CELL, iterations=2); lab, k = ndi.label(occ)
            if k == 0: continue
            big = 1 + int(np.argmax(ndi.sum(occ, lab, range(1, k + 1)))); m = lab == big; zi, ti_ = np.nonzero(m); z0_, z1_, t0_, t1_ = zi.min() * CELL, (zi.max() + 1) * CELL, ti_.min() * CELL - ht - 0.06, (ti_.max() + 1) * CELL - ht - 0.06
            fill = float(m.sum()) / max((zi.max() - zi.min() + 1) * (ti_.max() - ti_.min() + 1), 1); info.update(width=round(t1_ - t0_, 2), z0=round(z0_, 2), z1=round(z1_, 2), fill=round(fill, 2))
            wall = near_wall(np.array([cx, cy, zf]) + ax * oc + tx * (t0_ + t1_) / 2 + np.array([0, 0, (z0_ + z1_) / 2]), ax, 0.08)
            why = "폭이 좁음" if t1_ - t0_ < WMIN else "낮음" if z1_ - z0_ < HMIN else "윗판에 닿지 않음" if z1_ < zt - 0.10 else "책상 위의 물건" if z0_ > zt - 0.15 else "면이 듬성듬성" if fill < FILL else "벽" if wall else None
            if why is None and not (z0_ < 0.08 or (t1_ - t0_ >= 0.9 and fill >= 0.85)): why = "바닥에 닿지 않고 긴 뒷판도 아님(의자 등받이 등)"
            if why: info["why"] = why; skipped.append(info); continue
            inb = sel & (pt > t0_ - 0.02) & (pt < t1_ + 0.02); oo = po[inb]; o = np.argsort(oo); cw = np.cumsum(ar[inb][o]); lo, hi = oo[o][np.searchsorted(cw, 0.1 * cw[-1])], oo[o][np.searchsorted(cw, 0.9 * cw[-1])]
            if hi - lo < 0.016: mid = (lo + hi) / 2; lo, hi = mid - 0.009, mid + 0.009                               # 한쪽 면만 찍힌 판: 두께 1.8 cm
            z1_ = zt - 0.02; z0_ = 0.0 if z0_ < 0.08 else z0_
            if abs(t0_ + ht0) < 0.06: t0_ = -ht0
            if abs(t1_ - ht0) < 0.06: t1_ = ht0
            org = np.array([cx, cy, zf]); S_ = [inb & (n @ ax < 0), inb & (n @ ax > 0)]; mean = (CF[inb] * ar[inb, None]).sum(0) / ar[inb].sum()
            for side, o_ in ((0, lo), (1, hi)):                  # 양쪽 큰 면: 그쪽을 보는 원래 면의 색(없으면 반대쪽 것)
                s_ = S_[side] if ar[S_[side]].sum() > 0.02 else S_[1 - side]; tr = cKDTree(c[s_]); cs = CF[s_]
                quad_grid(org, o_, ax, tx, t0_, t1_, z0_, z1_, lambda P, tr=tr, cs=cs: cs[tr.query(P, k=min(8, len(cs)))[1]].reshape(len(P), -1, 3).mean(1))
            for (ta, tb, za, zb) in ((t0_, t0_, z0_, z1_), (t1_, t1_, z0_, z1_), (t0_, t1_, z0_, z0_)):     # 모서리 면 셋(양 끝 · 아래): 평균 색
                P = np.array([ax * oo_ + tx * t_ + np.array([0, 0, z_]) for oo_, t_, z_ in ((lo, ta, za), (hi, ta, za), (hi, tb, zb), (lo, tb, zb))]) + org; ev.append(P); ec.append(np.tile(mean, (4, 1))); ef.append(np.array([[base, base + 1, base + 2], [base, base + 2, base + 3]])); base += 4
            vr = V - np.array([cx, cy, 0.0], np.float32); vo, vt_, vz = vr @ ax, vr @ tx, V[:, 2] - zf           # 꼭짓점 셋이 모두 판 자리에 든 면만 지움 → 판 끝에 걸친 면은 남아 톱니 · 틈이 안 생김
            box = live & ((vt_ > t0_ - 0.02) & (vt_ < t1_ + 0.02) & (vz > z0_ - 0.02) & (vz < z1_ + 0.02) & (vo > lo - 0.03) & (vo < hi + 0.03))[F].all(1)
            kill |= box & ((np.abs(n @ ax) > 0.6) | ((po > lo) & (po < hi)))
            info.update(center=np.round(org + ax * (lo + hi) / 2 + tx * (t0_ + t1_) / 2 + np.array([0, 0, (z0_ + z1_) / 2]), 3).tolist(), normal=np.round(ax, 3).tolist(), thick_cm=round(100 * (hi - lo), 1), z0=round(z0_, 2), z1=round(z1_, 2), width=round(t1_ - t0_, 2)); made.append(info)
print(f"책상 밑 세로 판 {len(made)}장 (윗판 {len(tops)}장에서) · 건너뜀 {len(skipped)} · 지운 면 {int(kill.sum())} · {time.time() - t0:.0f}초"); [print("  만듦", m_) for m_ in made]; [print("  건너뜀", m_) for m_ in skipped]
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev:
    np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32)); np.save(os.path.join(out, "visual_drop.npy"), drop | kill)
res["desk_panels"] = made; res["desk_panels_skipped"] = skipped; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
