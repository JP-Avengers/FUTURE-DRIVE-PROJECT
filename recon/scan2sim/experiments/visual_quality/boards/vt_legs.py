"""끊긴 다리 잇기: 좌석 높이 아래에 떠 있는 토막(의자 다리 · 기둥 · 바퀴 조각)을 지우지 않고, 가장 가까운 것(다른 토막 · 좌석 · 바닥)과 막대로 이어 다리가 되게 함.
python vt_legs.py <작업> <vt 출력(바탕)> <새 출력> [--zmax=0.60] [--reach=0.15] [--dry]
사용자: "더 이어서 다리를 만들어야지. 토막을 지우는 게 아니라." (떠 있는 조각 지우기가 끊긴 다리 토막까지 지워 다리가 더 없어졌었다)
방법('아무것도 공중에 떠 있지 않다'를 지우는 대신 잇는 쪽으로 씀):
 - 남아 있는 원래 메쉬를 이어진 덩어리로 나눔. 넓이 0.25 m² 넘는 덩어리 · 판 · 덧붙인 면 · 바닥은 '받침'. 받침에 1.5 cm 안으로 닿은 작은 덩어리도 붙은 것.
 - 바닥에서 zmax 아래에 있고 어디에도 안 닿은 작은 덩어리(넓이 8 cm² 넘는 것)를, 붙은 것까지의 거리가 가까운 것부터(3 → 6 → 10 → reach cm) 차례로 잇는다. 이은 덩어리는 붙은 것이 되어 다음 덩어리가 거기에 이어짐 → 줄지어 끊긴 토막이 한 줄의 다리가 됨.
 - 잇는 막대: 두 덩어리의 가장 가까운 두 점 사이의 여덟모 기둥. 굵기는 그 토막의 굵기(긴 방향에 수직인 퍼짐, 0.8 ~ 2 cm), 색은 그 토막의 색.
 - 길쭉한 토막(길이 : 굵기 > 2.5)은 그 긴 방향에서 40도 넘게 벗어난 쪽으로는 잇지 않음(다리 옆구리에서 엉뚱한 데로 막대가 나가지 않게) — 4 cm 안 되는 짧은 이음은 방향을 안 따짐.
 - ② 좌석에서 내려온 다리 끝 ↔ 바닥의 바퀴도 이음(아래 코드의 설명) — 실제로 가장 크게 끊긴 곳.
지우는 것은 없다. 결과는 정점 색 메쉬 extra_NNN.npz."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, open3d as o3d, vtc, vt
from scipy.spatial import cKDTree
opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; ZMAX, REACH, DRY = opt("zmax", 0.60), opt("reach", 0.15), "--dry" in sys.argv; t0 = time.time(); TOUCH, BIG, AMIN = 0.015, 0.25, 0.0008
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); CF = C[F].mean(1); drop = np.load(os.path.join(src, "visual_drop.npy")); keep = np.flatnonzero(~drop); res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8"))
fl = [s for s in res["sheets"] if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]; zf = float(fl[0]["d"]) if fl else float(np.percentile(V[:, 2], 1))
m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F[keep])); cl, cn, ca = m.cluster_connected_triangles(); cl, ca = np.asarray(cl), np.asarray(ca); nc = len(ca); ck, ark, cfk = c[keep], ar[keep], CF[keep]
def tri_points(tv, tf, step=0.03):
    a_, b_, d_ = tv[tf[:, 0]], tv[tf[:, 1]], tv[tf[:, 2]]; L = np.maximum(np.linalg.norm(b_ - a_, axis=1), np.linalg.norm(d_ - a_, axis=1)); k = np.clip(np.ceil(L / step).astype(int), 1, 60); P = [a_, b_, d_]
    for kk in np.unique(k):
        if kk == 1: continue
        mm = k == kk; i, j = np.meshgrid(np.arange(kk + 1), np.arange(kk + 1)); ok = i + j <= kk; u_, w_ = (i[ok] / kk)[None, :, None], (j[ok] / kk)[None, :, None]; P.append((a_[mm][:, None] * (1 - u_ - w_) + b_[mm][:, None] * u_ + d_[mm][:, None] * w_).reshape(-1, 3))
    return np.vstack(P)
big = ca >= BIG; low = lambda P: P[P[:, 2] < zf + ZMAX + 0.25]; sup = [low(ck[big[cl]])]
for p in sorted(glob.glob(os.path.join(src, "sheet_*.npz")) + glob.glob(os.path.join(src, "extra_*.npz"))): s = np.load(p); sup.append(low(tri_points(s["v"].astype(np.float64), s["f"])))
for k_ in ("FloorFill", "FloorPatch"):
    if k_ in G: sup.append(tri_points(G[k_][0].astype(np.float64), G[k_][1], 0.05))
att_pts = np.vstack(sup); order = np.argsort(cl, kind="stable"); start = np.searchsorted(cl[order], np.arange(nc + 1)); pts = lambda k: ck[order[start[k]:start[k + 1]]]
hz = np.zeros(nc); np.add.at(hz, cl, ck[:, 2] * ark); hz = hz / np.maximum(ca, 1e-12) - zf; cand = np.flatnonzero(~big & (hz < ZMAX) & (hz > 0.01) & (ca >= AMIN)); T = cKDTree(att_pts)
free = [k for k in cand if T.query(pts(k), distance_upper_bound=TOUCH)[0].min() >= TOUCH]; n_touch = len(cand) - len(free)
ev, ef, ec, base, made, why = [], [], [], 0, [], dict(direction=0, far=0); TREE_ALL = cKDTree(ck)
def strut(p, q, r, col):
    global base
    d = q - p; L = float(np.linalg.norm(d)); d = d / L; a_ = np.cross(d, [0, 0, 1.0]); a_ = a_ / np.linalg.norm(a_) if np.linalg.norm(a_) > 1e-6 else np.array([1.0, 0, 0]); b_ = np.cross(d, a_); p, q = p - d * r, q + d * r      # 양 끝을 굵기만큼 덩어리 속으로
    ang = np.arange(8) * np.pi / 4; ring = np.cos(ang)[:, None] * a_[None] * r + np.sin(ang)[:, None] * b_[None] * r; P = np.vstack([p + ring, q + ring]); i = np.arange(8); j = (i + 1) % 8
    ev.append(P); ec.append(np.tile(col, (16, 1))); ef.append(np.vstack([np.c_[i, j, j + 8], np.c_[i, j + 8, i + 8]]) + base); base += 16
info = {}
for k in free:
    P = pts(k); w = ark[order[start[k]:start[k + 1]]]; mu = (P * w[:, None]).sum(0) / w.sum(); U, S_, Vt_ = np.linalg.svd((P - mu) * np.sqrt(w)[:, None], full_matrices=False); sd = S_ / np.sqrt(w.sum())
    info[k] = dict(P=P, axis=Vt_[0], elong=float(sd[0] / max(sd[1], 1e-4)), r=float(np.clip(1.5 * sd[1] if len(sd) > 1 else 0.01, 0.008, 0.02)), col=np.median(cfk[order[start[k]:start[k + 1]]], 0))
left = set(free)
for lim in (0.03, 0.06, 0.10, REACH):
    changed = True
    while changed:
        changed = False; T = cKDTree(att_pts); best = []
        for k in left:
            d_, i_ = T.query(info[k]["P"], distance_upper_bound=lim); j = int(np.argmin(d_))
            if np.isfinite(d_[j]): best.append((float(d_[j]), k, j, int(i_[j])))
        new = []
        for d_, k, j, i_ in sorted(best):
            p, q = info[k]["P"][j], att_pts[i_]; v_ = q - p; L = float(np.linalg.norm(v_))
            if L > 0.04 and info[k]["elong"] > 2.5 and abs(float(v_ @ info[k]["axis"])) / L < np.cos(np.radians(40)): why["direction"] += 1; continue
            if L > 1e-4: strut(p, q, info[k]["r"], info[k]["col"]); made.append(dict(center=np.round((p + q) / 2, 3).tolist(), normal=[1.0, 0.0, 0.0], gap_cm=round(100 * L, 1), radius_cm=round(100 * info[k]["r"], 1), height=round(float((p[2] + q[2]) / 2 - zf), 2)))
            new.append(k)
        if new:
            for k in new: left.discard(k)
            att_pts = np.vstack([att_pts] + [info[k]["P"] for k in new]); changed = True; why["direction"] = 0
# ② 좌석에서 내려온 다리 끝 ↔ 바닥의 바퀴: 실제 사진과 견줘 보니 가장 크게 끊긴 곳은 떠 있는 토막이 아니라 여기였다(둘 다 '붙어 있는 것'이라 ①에서는 안 이어짐).
#    다리 끝 = 바닥 위 12 ~ 50 cm 에서 아래로 가늘게 내려온 끝(2 cm 칸의 가장 낮은 면이, 둘레 6 cm 안에서 그보다 5 cm 안으로 낮은 칸이 12칸 아래 = 가는 것의 끝).
#    바퀴 = 바닥 위 3 ~ 12 cm 로 솟은 작은 것(둘레 6 cm 안에 그런 칸이 30칸 아래)이고 그 바로 위 20 cm 가 비어 있는 자리.
#    바퀴마다 수평 28 cm · 높이 차 4 ~ 42 cm 안에서 가장 가까운 다리 끝과 잇는다(수직에서 50도 안, 끝 하나에 바퀴 하나). 처음의 20 cm · 40도로는 밖으로 벌어진 의자 다리의 절반쯤만 이어졌다.
from scipy import ndimage as ndi
lv = ck[:, 2] - zf; x0, y0 = ck[:, 0].min(), ck[:, 1].min(); CE = 0.02; gi = ((ck[:, 0] - x0) / CE).astype(int); gj = ((ck[:, 1] - y0) / CE).astype(int); Wg, Hg = gi.max() + 1, gj.max() + 1
m1 = (lv > 0.12) & (lv < 0.50); low1 = np.full((Hg, Wg), np.inf); np.minimum.at(low1, (gj[m1], gi[m1]), lv[m1]); idx1 = np.full((Hg, Wg), -1); o1 = np.flatnonzero(m1); o1 = o1[np.argsort(-lv[o1])]; idx1[gj[o1], gi[o1]] = o1      # 칸마다 가장 낮은 면
m2 = (lv > 0.03) & (lv < 0.12); top2 = np.full((Hg, Wg), -np.inf); np.maximum.at(top2, (gj[m2], gi[m2]), lv[m2]); idx2 = np.full((Hg, Wg), -1); o2 = np.flatnonzero(m2); o2 = o2[np.argsort(lv[o2])]; idx2[gj[o2], gi[o2]] = o2
m3 = (lv > 0.13) & (lv < 0.33); above = np.zeros((Hg, Wg), bool); above[gj[m3], gi[m3]] = True
fp = np.ones((7, 7), bool); tips = []
for j, i in zip(*np.nonzero(np.isfinite(low1))):
    j0, j1, i0, i1 = max(j - 3, 0), j + 4, max(i - 3, 0), i + 4; nb = low1[j0:j1, i0:i1]
    if low1[j, i] <= nb.min() + 1e-6 and (nb < low1[j, i] + 0.05).sum() <= 12: tips.append(int(idx1[j, i]))
bump = np.isfinite(top2) & (top2 > 0) & ~ndi.binary_dilation(above, iterations=1); labb, kb = ndi.label(ndi.binary_dilation(bump, iterations=1)); wheels = []
for q in range(1, kb + 1):
    mq = (labb == q) & bump
    if mq.sum() == 0 or (labb == q).sum() > 60: continue
    jj, ii = np.nonzero(mq); t_ = int(np.argmax(top2[jj, ii])); wheels.append(int(idx2[jj[t_], ii[t_]]))
tips = np.array(tips, int); used = set(); n2 = 0; TT = cKDTree(ck[tips]) if len(tips) else None
for wi in wheels:
    if TT is None: break
    pw = ck[wi]; best = None
    for ti in TT.query_ball_point(pw, 0.45):
        if ti in used: continue
        pt = ck[tips[ti]]; dz = pt[2] - pw[2]; dh = float(np.linalg.norm(pt[:2] - pw[:2]))
        if 0.04 < dz < 0.42 and dh < 0.28 and dh < dz * np.tan(np.radians(50)) and (best is None or dh * dh + dz * dz < best[0]): best = (dh * dh + dz * dz, ti)
    if best is None: continue
    used.add(best[1]); pt = ck[tips[best[1]]]; col = np.median(cfk[TREE_ALL.query_ball_point(pt, 0.04)], 0); strut(pt, pw, 0.012, col); n2 += 1
    made.append(dict(center=np.round((pt + pw) / 2, 3).tolist(), normal=[1.0, 0.0, 0.0], gap_cm=round(100 * float(np.linalg.norm(pt - pw)), 1), radius_cm=1.2, height=round(float((pt[2] + pw[2]) / 2 - zf), 2), kind="leg_to_wheel"))
print(f"다리 끝 {len(tips)}곳 · 바퀴 {len(wheels)}곳 → 다리 끝 ↔ 바퀴 이음 {n2}개")
why["far"] = len(left); g = np.array([m_["gap_cm"] for m_ in made]) if made else np.zeros(0)
print(f"좌석 아래 작은 덩어리 {len(cand)}개: 닿아 있음 {n_touch} · 떠 있음 {len(free)} → 이음 {len(made)}개(틈 가운데값 {np.median(g) if len(g) else 0:.1f} cm · 가장 긴 것 {g.max() if len(g) else 0:.1f} cm) · 못 이음 {len(left)}(멀거나 방향이 안 맞음) · {time.time() - t0:.0f}초")
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev: np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32))
res["legs"] = sorted(made, key=lambda m_: -m_["gap_cm"]); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
