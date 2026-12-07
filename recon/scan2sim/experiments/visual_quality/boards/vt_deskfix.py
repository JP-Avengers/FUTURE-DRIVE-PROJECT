"""책상 윗판 둘레 손보기 — 실제 사진과 견줘 찾은 두 가지:
python vt_deskfix.py <작업> <vt 출력(바탕)> <새 출력> --before=<책상 단계(vt_desks) 앞 단계의 vt 출력> [--dry]
 ① 책상 사이 · 책상과 가림판 사이의 틈: 윗판을 직사각형으로 맞출 때 뒤쪽 가장자리(가림판 밑 · 물건에 가린 곳)가 몇 cm 모자라게 잡혀, 실제로는 붙어 있는 가림판 · 옆 책상과의 사이에 틈(톱니 가장자리)이 보임.
    → 윗판의 변마다 바깥 15 cm 안에 윗판 위로 선 면(가림판 — 변 길이의 1/4 넘게)이 있으면 그 면까지, 나란한 다른 윗판의 변(높이 차 2 cm 안, 틈 12 cm 안)이 있으면 가운데까지 윗판을 늘림.
      늘린 띠는 그 판에 네모를 덧붙임(색은 변의 텍스쳐 색을 그대로 이어 씀). 띠 자리의, 윗판 높이 ~ 10 cm 아래에 통째로 든 원래 면은 지움.
 ② 의자 등받이의 톱니: 책상 단계가 윗판 바로 아래 띠의 원래 면을 지울 때(under_band) 책상 안으로 밀어 넣은 의자 등받이의 그 높이 부분도 지워, 등받이가 윗판 높이에서 톱니로 끊김.
    → (아래 줄에 이어짐)
 ③ 빈 자리 책상: 마주 붙은 책상 묶음에서 한 자리만 윗판이 안 만들어진 곳(위에 물건이 많아 윗판으로 안 잡힌 책상). 이웃 윗판이 정해 주는 자리에, 그 자리의 40 % 넘게에 책상 면이 찍혀 있을 때만 판(스캔 색)을 놓음.
 ②의 방법: 책상 단계가 지운 띠의 서 있는 면 가운데, 바로 위(윗판 위 1 ~ 15 cm)에 서 있는 면이 남아 있는 자리(6 cm 안)의 것은 되살림 = 윗판 높이를 위에서 아래로 지나가는 물건은 남김."""
import sys, os, json, shutil, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt
from scipy import ndimage as ndi
opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v); job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DRY = "--dry" in sys.argv; t0 = time.time(); REACH, GAPD, CELL = 0.15, 0.12, 0.02
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); live = ~drop; res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8"))
before = np.load(os.path.join(opt("before", ""), "visual_drop.npy")) if opt("before", "") else None
tops = [i for i, s in enumerate(res["sheets"]) if s.get("kind") == "desk"]; T = {}
for i in tops:
    d = np.load(os.path.join(src, f"sheet_{i:03d}.npz")); v = d["v"].astype(np.float64); zt = float(v[:, 2].max()); top = v[v[:, 2] > zt - 0.004]; hull = cv2.convexHull(top[:, :2].astype(np.float32)).reshape(-1, 2).astype(np.float64)
    if cv2.contourArea(hull.astype(np.float32)) < 0: hull = hull[::-1]
    ctr = hull.mean(0); T[i] = dict(v=v, f=d["f"], uv=d["uv"].astype(np.float64), zt=zt, hull=hull, ctr=ctr)
def edges(t):
    h = t["hull"]; E = []
    for a in range(len(h)):
        p, q = h[a], h[(a + 1) % len(h)]; tv = q - p; L = float(np.linalg.norm(tv)); tv = tv / L; e = np.array([tv[1], -tv[0]])
        if e @ (p - t["ctr"]) < 0: e = -e
        E.append(dict(p=p, q=q, t=tv, e=e, L=L))
    return E
restore = np.zeros(len(F), bool); kill = np.zeros(len(F), bool); log = []; new_geo = {}
for i, t in T.items():
    zt = t["zt"]; xy = c[:, :2]
    # ② 의자 등받이 되살리기
    if before is not None:
        x0, y0 = t["hull"].min(0) - 0.3; W_, H_ = (np.ceil((t["hull"].max(0) + 0.3 - [x0, y0]) / CELL)).astype(int) + 1; ij = np.floor((xy - [x0, y0]) / CELL).astype(int); inm = (ij[:, 0] >= 0) & (ij[:, 0] < W_) & (ij[:, 1] >= 0) & (ij[:, 1] < H_)
        poly = np.zeros((H_, W_), np.uint8); cv2.fillPoly(poly, [np.round((t["hull"] - [x0, y0]) / CELL).astype(np.int32)], 1); poly = ndi.binary_dilation(poly > 0, iterations=3)
        above = live & inm & (c[:, 2] > zt + 0.03) & (c[:, 2] < zt + 0.18) & (np.abs(n[:, 2]) < 0.6); sup = np.zeros((H_, W_), bool); sup[ij[above, 1], ij[above, 0]] = True; sup = ndi.binary_dilation(sup, iterations=3) & poly
        # 되살릴 면은 조금 누운 것까지(0.6 으로 하니 등받이에 작은 세모 구멍이 남았다)
        # 윗판 바로 위 5 cm(윗판에 붙은 면을 지울 때 같이 지워진 서 있는 면)도 되살림
        cand = np.flatnonzero(drop & ~before & inm & (c[:, 2] > zt - 0.22) & (c[:, 2] <= zt + 0.05) & (np.abs(n[:, 2]) < np.where(c[:, 2] <= zt + 0.01, 0.85, 0.6))); r = cand[sup[ij[cand, 1], ij[cand, 0]]]; restore[r] = True
        if len(r): log.append(dict(desk_sheet=i, restored_faces=int(len(r)), restored_m2=round(float(ar[r].sum()), 3)))
    # ① 틈 메우기
    for E in edges(t):
        p, q, tv, e, L = E["p"], E["q"], E["t"], E["e"], E["L"]; s = (xy - p) @ e; al = (xy - p) @ tv; g, what = 0.0, None
        m = live & (s > 0.005) & (s < REACH) & (al > 0.05) & (al < L - 0.05) & (c[:, 2] > zt + 0.02) & (c[:, 2] < zt + 0.30) & (np.abs(n[:, :2] @ e) > 0.7)
        if ar[m].sum() > 0:
            hist = np.bincount((s[m] / 0.01).astype(int), weights=ar[m], minlength=int(REACH / 0.01) + 1); win = np.convolve(hist, np.ones(3), "same"); hit = np.flatnonzero(win >= 0.25 * L * 0.28)
            if len(hit): g, what = float(hit[0] * 0.01 + 0.005), "가림판"
        if what is None:
            for j, t2 in T.items():
                if j == i or abs(t2["zt"] - zt) > 0.02: continue
                for E2 in edges(t2):
                    if E2["e"] @ e > -0.98: continue
                    gap = float((E2["p"] - p) @ e); a0_, a1_ = sorted([(E2["p"] - p) @ tv, (E2["q"] - p) @ tv]); ov = min(a1_, L) - max(a0_, 0)
                    if 0.005 < gap < GAPD and ov > 0.3: g, what = gap / 2 + 0.001, f"옆 책상({j})"
        if what is None or g < 0.01: continue
        g_ = g - (0.015 if what == "가림판" else 0.0)                 # 띠는 가림판 면까지 늘리되, 지우는 것은 그 1.5 cm 앞까지만 (가림판의 앞면은 남김)
        # 띠: 변의 두 끝 → 바깥으로 g. 텍스쳐 좌표는 변 위의 것을 그대로(가장자리 색을 이어 씀)
        A_ = np.c_[t["v"][:, :2], np.ones(len(t["v"]))]; M = np.linalg.lstsq(A_, t["uv"], rcond=None)[0]; uvp, uvq = np.r_[p, 1] @ M, np.r_[q, 1] @ M; inn = 0.01
        uvp_i, uvq_i = np.r_[p - e * inn, 1] @ M, np.r_[q - e * inn, 1] @ M                                         # 가장자리 1 cm 안쪽의 색 (맨 끝 화소는 배경이 섞였을 수 있음)
        sv = np.array([np.r_[p, zt], np.r_[q, zt], np.r_[q + e * g, zt], np.r_[p + e * g, zt]]); suv = np.array([uvp_i, uvq_i, uvq_i, uvp_i]); new_geo.setdefault(i, []).append((sv, suv))
        vs = (V[:, :2] - p) @ e; va = (V[:, :2] - p) @ tv; vin = (vs > -0.01) & (vs < g_ + 0.005) & (va > -0.01) & (va < L + 0.01) & (V[:, 2] > zt - 0.10) & (V[:, 2] < zt + 0.012); k_ = live & vin[F].all(1); kill |= k_
        log.append(dict(desk_sheet=i, edge_len=round(L, 2), extend_cm=round(100 * g, 1), to=what, faces_removed=int(k_.sum())))
# ③ 빈 자리 책상: 마주 붙은 책상 묶음에서 한 자리만 윗판이 안 만들어진 곳 (위에 물건이 많아 깊이 지도에서 윗판으로 안 잡힌 책상 — 원래 면이 찢어진 채 남아, 돌려 보면 크게 뚫려 보임).
#    자리는 이웃이 정해 줌: 긴 윗판 A 와 마주 본(틈 25 cm 안) 짧은 윗판 B 가 A 보다 60 cm 넘게 짧으면, B 옆의 남는 자리(B 와 같은 깊이, A 의 끝까지)가 후보.
#    그 자리의 40 % 넘게에 윗판 높이(±4 cm)의 위를 보는 원래 면이 있을 때만 판을 놓음 = 스캔에 책상 면이 실제로 찍힌 자리만. 색은 그 면들의 색(스캔 색), 두께 2.5 cm.
ev, ef, ec, base, slots = [], [], [], 0, []
def rect_of(t):
    (cx, cy), (w_, h_), ang = cv2.minAreaRect(t["hull"].astype(np.float32)); a_ = np.radians(ang); return np.array([cx, cy]), np.array([np.cos(a_), np.sin(a_)]), np.array([-np.sin(a_), np.cos(a_)]), w_ / 2, h_ / 2
from scipy.spatial import cKDTree
CF = C[F].mean(1)
for i, A in T.items():
    ca, ua, va, hu, hv = rect_of(A)
    for j, B in T.items():
        if j == i or abs(B["zt"] - A["zt"]) > 0.02: continue
        cb, ub, vb, _, _ = rect_of(B)
        if max(abs(float(ua @ ub)), abs(float(ua @ vb))) < 0.99: continue
        q = (B["hull"] - ca); bu, bv = q @ ua, q @ va
        for ax_p, ax_t, hp, ht, bp, bt in ((ua, va, hu, hv, bu, bv), (va, ua, hv, hu, bv, bu)):      # ax_p: 마주 보는 방향, ax_t: 나란히 가는 방향
            side = 1 if bp.min() > hp else -1 if bp.max() < -hp else 0
            if side == 0: continue
            gap = bp.min() - hp if side > 0 else -hp - bp.max()
            if not (0 <= gap < 0.25) or bt.min() < -ht - 0.1 or bt.max() > ht + 0.1: continue
            for t0_, t1_ in ((-ht, bt.min()), (bt.max(), ht)):
                if t1_ - t0_ < 0.6: continue
                p0_, p1_ = bp.min(), bp.max(); zt = B["zt"]; corners = np.array([ca + ax_p * a_ + ax_t * b_ for a_, b_ in ((p0_, t0_), (p1_, t0_), (p1_, t1_), (p0_, t1_))]); cen = corners.mean(0)
                if any(cv2.pointPolygonTest(t2["hull"].astype(np.float32), (float(cen[0]), float(cen[1])), False) >= 0 for t2 in T.values()) or any(np.linalg.norm(cen - s_["center"]) < 0.3 for s_ in slots): continue
                rp, rt = (c[:, :2] - ca) @ ax_p, (c[:, :2] - ca) @ ax_t; inr = (rp > p0_) & (rp < p1_) & (rt > t0_) & (rt < t1_); upf = live & inr & (n[:, 2] > 0.8) & (np.abs(c[:, 2] - zt) < 0.04)
                g = np.zeros((int((t1_ - t0_) / CELL) + 1, int((p1_ - p0_) / CELL) + 1), bool); g[((rt[upf] - t0_) / CELL).astype(int), ((rp[upf] - p0_) / CELL).astype(int)] = True; cov = float(ndi.binary_closing(g, iterations=1).mean()); info = dict(slot_center=np.round(cen, 2).tolist(), size=[round(float(p1_ - p0_), 2), round(float(t1_ - t0_), 2)], next_to=[i, j], covered=round(cov, 2))
                if cov < 0.40: info["why"] = "그 자리에 책상 면이 찍혀 있지 않음"; log.append(info); continue
                tr = cKDTree(c[upf]); cs = CF[upf]; ps, ts = np.linspace(p0_, p1_, int((p1_ - p0_) / CELL) + 2), np.linspace(t0_, t1_, int((t1_ - t0_) / CELL) + 2); Pg, Tg = np.meshgrid(ps, ts); P = np.c_[ca[None] + ax_p[None] * Pg.reshape(-1, 1) + ax_t[None] * Tg.reshape(-1, 1), np.full(Pg.size, zt)]
                idx = np.arange(len(P)).reshape(len(ts), len(ps)) + base; base += len(P); q0, q1, q2, q3 = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, 1:].ravel(), idx[1:, :-1].ravel(); ev.append(P); ec.append(cs[tr.query(P, k=min(8, len(cs)))[1]].reshape(len(P), -1, 3).mean(1)); ef += [np.c_[q0, q1, q2], np.c_[q0, q2, q3]]
                mean = np.median(cs, 0); c3 = np.c_[corners, np.full(4, zt)]; lo3 = c3 - [0, 0, 0.025]
                for a_ in range(4):                               # 옆면 넷 + 아랫면
                    b_ = (a_ + 1) % 4; ev.append(np.array([c3[a_], c3[b_], lo3[b_], lo3[a_]])); ec.append(np.tile(mean * 0.9, (4, 1))); ef.append(np.array([[0, 1, 2], [0, 2, 3]]) + base); base += 4
                ev.append(lo3); ec.append(np.tile(mean * 0.8, (4, 1))); ef.append(np.array([[0, 2, 1], [0, 3, 2]]) + base); base += 4
                vp, vt_ = (V[:, :2] - ca) @ ax_p, (V[:, :2] - ca) @ ax_t; vin = (vp > p0_ - 0.01) & (vp < p1_ + 0.01) & (vt_ > t0_ - 0.01) & (vt_ < t1_ + 0.01) & (V[:, 2] > zt - 0.10) & (V[:, 2] < zt + 0.015); k_ = live & vin[F].all(1); kill |= k_
                info.update(center=cen.tolist(), faces_removed=int(k_.sum())); slots.append(info); log.append(info)
print(f"책상 둘레: 빈 자리 책상 {len(slots)} · 늘린 변 {sum('extend_cm' in l for l in log)} · 되살린 면 {int(restore.sum())} · 지운 면 {int(kill.sum())} · {time.time() - t0:.0f}초"); [print("  ", l) for l in log]
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out)
for i, strips in new_geo.items():
    t = T[i]; v, f, uv = [t["v"]], [t["f"]], [t["uv"]]; base = len(t["v"])
    for sv, suv in strips: v.append(sv); uv.append(suv); f.append(np.array([[0, 1, 2], [0, 2, 3]]) + base); base += 4
    np.savez(os.path.join(out, f"sheet_{i:03d}.npz"), v=np.vstack(v).astype(np.float32), f=np.vstack(f).astype(np.int64), uv=np.vstack(uv).astype(np.float32))
if ev:
    import glob
    np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32))
np.save(os.path.join(out, "visual_drop.npy"), (drop & ~restore) | kill); res["deskfix"] = log; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
