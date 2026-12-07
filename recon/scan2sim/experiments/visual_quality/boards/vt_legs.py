"""끊긴 다리 잇기: 좌석 높이 아래에 떠 있는 토막(의자 다리 · 기둥 · 바퀴 조각)을 지우지 않고, 가장 가까운 것(다른 토막 · 좌석 · 바닥)과 막대로 이어 다리가 되게 함.
python vt_legs.py <작업> <vt 출력(바탕)> <새 출력> [--zmax=0.60] [--reach=0.15] [--dry] [--dump=<npz>]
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
# ② 의자의 바퀴 ↔ 그 의자의 몸(좌석 · 좌석에서 내려온 다리 토막): 실제 사진과 견줘 보니 가장 크게 끊긴 곳은 떠 있는 토막이 아니라 여기였다.
#    처음 판(다리 끝 190곳 ↔ 바퀴 107곳을 가까운 것끼리)은 평면도로 보니 '다리 끝' · '바퀴'의 대부분이 벽 밑동 · 책상 발이었고, 이은 36개 가운데 벽 · 책상 옆의 엉뚱한 막대가 섞여 있었다
#    (실제 사진으로 확인: 책상 서랍장 옆 구멍에 흰 막대 · 벽 모서리에 막대). 회의 의자 다리는 다리 끝 자체가 안 찍혀 절반이 그대로였다. → 의자인 것부터 확인하고 잇는다.
#    바퀴 = 바닥 위 3 ~ 12 cm 로 솟은 작은 것 가운데 (가) 바닥 위 면만으로 이어 봤을 때 좌석 높이(30 cm)까지 닿지 않고(별 모양 받침처럼 이미 이어진 것은 뺌)
#           (나) 수평 30 cm 안에 좌석(바닥 위 36 ~ 56 cm 의 누운 면)이 0.02 m² 넘게 있는 것 = 의자 밑의 바퀴.
#    이을 곳 = 좌석 높이까지 닿는 덩어리(의자의 몸)의 면 가운데, 바퀴 위쪽 원뿔(수직에서 50도 · 수평 28 cm) 안에서 가장 가까운 점 — 다리 토막이 내려와 있으면 그 끝, 없으면 좌석 밑 가장자리.
from scipy import ndimage as ndi
nk = n[keep]; lv = ck[:, 2] - zf; SEAT0, SEAT1, REACH_Z, SEAT_R, SEAT_A, CONE, HMAX = 0.36, 0.56, 0.30, 0.30, 0.02, 50.0, 0.28
hi = np.flatnonzero(lv > 0.03); m2 = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F[keep][hi])); c2 = np.asarray(m2.cluster_connected_triangles()[0]); top_c = np.zeros(c2.max() + 1 if len(c2) else 1); np.maximum.at(top_c, c2, lv[hi])
comp = np.full(len(ck), -1); comp[hi] = c2; reach = np.zeros(len(ck), bool); reach[hi] = top_c[c2] > REACH_Z      # 면마다: 좌석 높이까지 닿는 덩어리에 속하나
seat_i = np.flatnonzero((np.abs(nk[:, 2]) > 0.7) & (lv > SEAT0) & (lv < SEAT1)); TS = cKDTree(ck[seat_i, :2]) if len(seat_i) else None
body_i = np.flatnonzero(reach & (lv > 0.10) & (lv < SEAT1)); TB = cKDTree(ck[body_i]) if len(body_i) else None
x0, y0 = ck[:, 0].min(), ck[:, 1].min(); CE = 0.02; gi = ((ck[:, 0] - x0) / CE).astype(int); gj = ((ck[:, 1] - y0) / CE).astype(int); Wg, Hg = gi.max() + 1, gj.max() + 1
mw = (lv > 0.03) & (lv < 0.12) & ~reach; top2 = np.full((Hg, Wg), -np.inf); np.maximum.at(top2, (gj[mw], gi[mw]), lv[mw]); idx2 = np.full((Hg, Wg), -1); o2 = np.flatnonzero(mw); o2 = o2[np.argsort(lv[o2])]; idx2[gj[o2], gi[o2]] = o2
bump = np.isfinite(top2); labb, kb = ndi.label(ndi.binary_dilation(bump, iterations=1)); wheels, skip = [], dict(big=0, no_seat=0, no_body=0)
for q in range(1, kb + 1):
    mq = (labb == q) & bump
    if mq.sum() == 0: continue
    if (labb == q).sum() > 60: skip["big"] += 1; continue                                  # 바퀴보다 큰 것(걸레받이 · 상자 밑동)
    jj, ii = np.nonzero(mq); t_ = int(np.argmax(top2[jj, ii])); wi = int(idx2[jj[t_], ii[t_]])
    if TS is None or ark[seat_i[TS.query_ball_point(ck[wi, :2], SEAT_R)]].sum() < SEAT_A: skip["no_seat"] += 1; continue      # 위에 좌석이 없음 = 의자 바퀴가 아님
    wheels.append(wi)
n2 = 0; pairs = []; leg_cols = []; todo = []
for wi in wheels:
    pw = ck[wi]; best = None
    for bi in (TB.query_ball_point(pw, 0.60) if TB is not None else []):
        pt = ck[body_i[bi]]; dz = pt[2] - pw[2]; dh = float(np.linalg.norm(pt[:2] - pw[:2]))
        if dz > 0.04 and dh < HMAX and dh < dz * np.tan(np.radians(CONE)) and (best is None or dh * dh + dz * dz < best[0]): best = (dh * dh + dz * dz, int(body_i[bi]))
    if best is None: skip["no_body"] += 1; continue
    pt = ck[best[1]]; thin = lv[best[1]] < SEAT0 - 0.04; col = np.median(cfk[TREE_ALL.query_ball_point(pt, 0.04)], 0)      # 좌석보다 아래에 닿았으면 다리 토막 → 그 색이 다리 색
    if thin: leg_cols.append(col)
    todo.append((pt, pw, col, thin))
leg_col = np.median(leg_cols, 0) if leg_cols else np.array([0.6, 0.6, 0.6])                # 토막이 없어 좌석에 바로 닿는 다리는 이 방의 다리 토막 색으로(좌석 천 색이 아니라)
for pt, pw, col, thin in todo:
    strut(pt, pw, 0.012, col if thin else leg_col); n2 += 1; pairs.append((pt, pw))
    made.append(dict(center=np.round((pt + pw) / 2, 3).tolist(), normal=[1.0, 0.0, 0.0], gap_cm=round(100 * float(np.linalg.norm(pt - pw)), 1), radius_cm=1.2, height=round(float((pt[2] + pw[2]) / 2 - zf), 2), kind="leg_to_wheel", to="stub" if thin else "seat"))
tips = np.zeros(0, int)
print(f"의자 바퀴 {len(wheels)}곳(뺀 것: 큰 것 {skip['big']} · 위에 좌석 없음 {skip['no_seat']}) → 바퀴 ↔ 의자 몸 이음 {n2}개(다리 토막에 {sum(t[3] for t in todo)} · 좌석에 {sum(not t[3] for t in todo)}) · 이을 곳 없음 {skip['no_body']}")
why["far"] = len(left); g = np.array([m_["gap_cm"] for m_ in made]) if made else np.zeros(0)
print(f"좌석 아래 작은 덩어리 {len(cand)}개: 닿아 있음 {n_touch} · 떠 있음 {len(free)} → 이음 {len(made)}개(틈 가운데값 {np.median(g) if len(g) else 0:.1f} cm · 가장 긴 것 {g.max() if len(g) else 0:.1f} cm) · 못 이음 {len(left)}(멀거나 방향이 안 맞음) · {time.time() - t0:.0f}초")
dump = next((x[7:] for x in sys.argv if x.startswith("--dump=")), None)      # 살펴보기용: 다리 끝 · 바퀴 · 이은 쌍의 자리
if dump: np.savez(dump, tips=ck[tips] if len(tips) else np.zeros((0, 3)), wheels=ck[np.array(wheels, int)] if wheels else np.zeros((0, 3)), pairs=np.array(pairs).reshape(-1, 2, 3), zf=zf)
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev: np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32))
res["legs"] = sorted(made, key=lambda m_: -m_["gap_cm"]); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
