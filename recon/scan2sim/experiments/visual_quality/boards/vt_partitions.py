"""책상 위 가림판(파티션)을 곧은 판으로: 책상 윗판의 변을 따라 윗판 위로 선 판을 두께 있는 직사각형 판으로 바꿈.
python vt_partitions.py <작업> <vt 출력(바탕)> <새 출력> [--dry]
실제 사진과 견준 문제: 가림판이 가까이서 보면 찢어져 있고(구멍 · 너덜너덜한 끝) 위 가장자리가 물결침. 실제는 곧은 직사각형 판.
찾는 법: 책상 윗판(desk 판)의 변마다, 변 바깥 -3 ~ +15 cm · 윗판 위 2 ~ 90 cm 에서 그 변과 나란히 선 원래 면을 모음(변을 따라서는 양 끝 밖 60 cm 까지 — 가림판은 책상보다 길 수 있음).
 앞면 = 책상 쪽을 보는 면이 몰린 자리, 뒷면 = 반대쪽을 보는 면이 몰린 자리(없으면 두께 3 cm). (변 방향, 높이) 2 cm 칸에 쌓아 가장 큰 덩어리의 테두리 = 판.
 조건: 폭 40 cm · 높이 25 cm 넘음 · 아래 끝이 윗판에서 12 cm 안 · 그 직사각형의 60 % 넘게 면이 있음 · 벽 판과 같은 자리가 아님.
만드는 것: 두께 있는 상자(윗판 높이 ~ 잰 위 끝). 양쪽 큰 면은 2 cm 격자 + 그쪽을 보는 가까운 원래 면 8개의 평균 색(스캔 색), 옆 · 윗면은 평균 색.
지우는 것: 꼭짓점 셋이 모두 판 자리(앞뒤 3 cm)에 든 원래 면 가운데 판과 나란한 면과 판 속에 든 면만 — 가림판에 기대 놓은 물건 · 앞의 모니터는 남음."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DRY = "--dry" in sys.argv; t0 = time.time(); CELL, WMIN, HMIN, FILL = 0.02, 0.40, 0.25, 0.60
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); CF = C[F].mean(1); drop = np.load(os.path.join(src, "visual_drop.npy")); live = ~drop; res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8"))
ev, ef, ec, base, kill, made, skipped = [], [], [], 0, np.zeros(len(F), bool), [], []; up = np.array([0, 0, 1.0])
def near_wall(pt, ax3, tol):
    """pt 가 벽 판(kind wall) 위인가: 그 판과 나란하고 tol 안이며, 그 판이 실제로 덮은 범위(꼭짓점 상자 + 20 cm) 안일 때만 (끝없는 평면으로 보면 작은 벽 조각 판의 연장선 위에 있는 가구 판까지 벽이 됨)"""
    for wi, w_ in enumerate(res["sheets"]):
        if w_.get("kind") != "wall" or abs(float(np.dot(w_["n"], ax3))) < 0.95 or abs(float(np.dot(w_["n"], pt)) - w_["d"]) > tol: continue
        if wi not in WBOX: wv = np.load(os.path.join(src, f"sheet_{wi:03d}.npz"))["v"]; WBOX[wi] = (wv.min(0) - 0.2, wv.max(0) + 0.2)
        if (pt > WBOX[wi][0]).all() and (pt < WBOX[wi][1]).all(): return True
    return False
WBOX = {}
def quad(P4, col):
    global base
    ev.append(np.array(P4)); ec.append(np.tile(col, (4, 1))); ef.append(np.array([[0, 1, 2], [0, 2, 3]]) + base); base += 4
def grid(org, tv3, a0, a1, z0, z1, col):
    global base
    ts, zs = np.linspace(a0, a1, max(2, int((a1 - a0) / CELL) + 1)), np.linspace(z0, z1, max(2, int((z1 - z0) / CELL) + 1)); T_, Z_ = np.meshgrid(ts, zs); P = org[None] + tv3[None] * T_.reshape(-1, 1) + up[None] * Z_.reshape(-1, 1)
    idx = np.arange(len(P)).reshape(len(zs), len(ts)) + base; base += len(P); q0, q1, q2, q3 = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, 1:].ravel(), idx[1:, :-1].ravel(); ev.append(P); ec.append(col(P)); ef.append(np.c_[q0, q1, q2]); ef.append(np.c_[q0, q2, q3])
for i, sh in enumerate(res["sheets"]):
    if sh.get("kind") != "desk": continue
    v = np.load(os.path.join(src, f"sheet_{i:03d}.npz"))["v"].astype(np.float64); zt = float(v[:, 2].max()); top = v[v[:, 2] > zt - 0.004]; hull = cv2.convexHull(top[:, :2].astype(np.float32)).reshape(-1, 2).astype(np.float64); ctr = hull.mean(0)
    for a in range(len(hull)):
        p, q = hull[a], hull[(a + 1) % len(hull)]; tv = q - p; L = float(np.linalg.norm(tv))
        if L < 0.3: continue
        tv = tv / L; e = np.array([tv[1], -tv[0]]); e = -e if e @ (p - ctr) < 0 else e; s = (c[:, :2] - p) @ e; al = (c[:, :2] - p) @ tv; zz = c[:, 2] - zt; ne = n[:, :2] @ e
        reg = live & ~kill & (s > -0.03) & (s < 0.15) & (al > -0.6) & (al < L + 0.6) & (zz > 0.02) & (zz < 0.90) & (np.abs(n[:, 2]) < 0.4) & (np.abs(ne) > 0.8)
        fr = reg & (ne < 0)                                      # 책상 쪽을 보는 면
        if ar[fr].sum() < 0.08: continue
        h = np.convolve(np.bincount(((s[fr] + 0.03) / 0.01).astype(int), weights=ar[fr], minlength=19), np.ones(3), "same"); s0 = float(np.argmax(h)) * 0.01 - 0.03 + 0.005; info = dict(desk_sheet=i, edge_len=round(L, 2), front_cm=round(100 * s0, 1))
        bk = reg & (ne > 0) & (s > s0 + 0.01) & (s < s0 + 0.08); s1 = s0 + 0.03
        if ar[bk].sum() > 0.05: hb_ = np.convolve(np.bincount(((s[bk] - s0) / 0.01).astype(int), weights=ar[bk], minlength=9), np.ones(3), "same"); s1 = s0 + float(np.argmax(hb_)) * 0.01 + 0.005
        sel = reg & (s > s0 - 0.025) & (s < s1 + 0.025); na, nz = int((L + 1.2) / CELL) + 1, int(0.9 / CELL) + 1; ia, iz = np.clip(((al[sel] + 0.6) / CELL).astype(int), 0, na - 1), np.clip((zz[sel] / CELL).astype(int), 0, nz - 1)
        occ = np.zeros((nz, na)); np.add.at(occ, (iz, ia), ar[sel]); occ = ndi.binary_closing(occ > 0.3 * CELL * CELL, iterations=2); lab, k = ndi.label(occ)
        if k == 0: continue
        m = lab == 1 + int(np.argmax(ndi.sum(occ, lab, range(1, k + 1)))); zi, ai = np.nonzero(m); z0, z1, a0, a1 = zi.min() * CELL, (zi.max() + 1) * CELL, ai.min() * CELL - 0.6, (ai.max() + 1) * CELL - 0.6
        # 테두리는 줄 · 칸마다 절반 넘게 찬 범위로 (삐죽 나온 조각 때문에 판이 커지지 않게)
        rows = m.sum(1) >= 0.5 * m.sum(1).max(); cols = m.sum(0) >= 0.35 * m.sum(0).max(); z1 = (np.flatnonzero(rows).max() + 1) * CELL; a0, a1 = np.flatnonzero(cols).min() * CELL - 0.6, (np.flatnonzero(cols).max() + 1) * CELL - 0.6
        fill = float(m[:int(z1 / CELL), int((a0 + 0.6) / CELL):int((a1 + 0.6) / CELL)].mean()) if z1 > 0 and a1 > a0 else 0.0; info.update(width=round(a1 - a0, 2), z0=round(z0, 2), height=round(z1, 2), thick_cm=round(100 * (s1 - s0), 1), fill=round(fill, 2))
        org = np.r_[p, zt]; e3, t3 = np.r_[e, 0], np.r_[tv, 0]; mid = org + e3 * (s0 + s1) / 2 + t3 * (a0 + a1) / 2
        wall = near_wall(mid + up * 0.2, e3, 0.10)
        why = "폭이 좁음" if a1 - a0 < WMIN else "낮음" if z1 < HMIN else "윗판에서 떠 있음" if z0 > 0.12 else "면이 듬성듬성" if fill < FILL else "벽" if wall else None
        if why: info["why"] = why; skipped.append(info); continue
        inb = sel & (al > a0 - 0.02) & (al < a1 + 0.02) & (zz < z1 + 0.02); mean = (CF[inb] * ar[inb, None]).sum(0) / ar[inb].sum(); S_ = [inb & (ne < 0), inb & (ne > 0)]
        for side, s_ in ((0, s0), (1, s1)):
            f_ = S_[side] if ar[S_[side]].sum() > 0.03 else S_[1 - side]; tr = cKDTree(c[f_]); cs = CF[f_]
            grid(org + e3 * s_ + t3 * a0, t3, 0.0, a1 - a0, 0.0, z1, lambda P, tr=tr, cs=cs: cs[tr.query(P, k=min(8, len(cs)))[1]].reshape(len(P), -1, 3).mean(1))
        o0, o1 = org + e3 * s0, org + e3 * s1
        quad([o0 + t3 * a0 + up * z1, o1 + t3 * a0 + up * z1, o1 + t3 * a1 + up * z1, o0 + t3 * a1 + up * z1], mean)                 # 윗면
        for a_ in (a0, a1): quad([o0 + t3 * a_, o1 + t3 * a_, o1 + t3 * a_ + up * z1, o0 + t3 * a_ + up * z1], mean)                   # 양 끝
        vs, va, vz = (V[:, :2] - p) @ e, (V[:, :2] - p) @ tv, V[:, 2] - zt; vin = (vs > s0 - 0.03) & (vs < s1 + 0.03) & (va > a0 - 0.02) & (va < a1 + 0.02) & (vz > -0.01) & (vz < z1 + 0.02)
        k_ = live & vin[F].all(1) & ((np.abs(ne) > 0.6) | ((s > s0) & (s < s1))); kill |= k_; info.update(center=np.round(mid + up * z1 / 2, 3).tolist(), normal=np.round(e3, 3).tolist(), faces_removed=int(k_.sum())); made.append(info)
print(f"가림판 {len(made)}장 · 건너뜀 {len(skipped)} · 지운 면 {int(kill.sum())} · {time.time() - t0:.0f}초"); [print("  만듦", m_) for m_ in made]; [print("  건너뜀", m_) for m_ in skipped]
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev:
    np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32)); np.save(os.path.join(out, "visual_drop.npy"), drop | kill)
res["partitions"] = made; res["partitions_skipped"] = skipped; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
