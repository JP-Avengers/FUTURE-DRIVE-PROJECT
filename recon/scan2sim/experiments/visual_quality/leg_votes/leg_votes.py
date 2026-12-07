"""의자 다리를 사진으로 세우기(3D 투표) — 설계 DESIGN.md, 할 일 PLAN.md.
python leg_votes.py <작업> <vt 출력(바탕)> <새 출력> [--chair=i,j] [--dump=<폴더>] [--stage=chairs|vote|all]
의자 밑 공간을 1 cm 칸으로 나눠, 칸마다 여러 사진에 비춰 '막대' 위에 떨어지는 비율로 표를 주고, 여러 방향에서 함께 표를 받은 칸만 다리로 남김.
사진은 영상의 모든 프레임(자세는 views.py 로 끼워 넣음)에서 방향이 고르게 퍼지게 고름. 있던 메쉬는 지우지 않고, 찍히지 않은 다리를 지어내지 않는다."""
import sys, os, json, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, vt, views
from scipy import ndimage as ndi
from scipy.spatial import cKDTree

SEAT0, SEAT1 = 0.36, 0.56          # 좌석 높이(바닥 위)
SEAT_AMIN, SEAT_AMAX = 0.08, 0.60  # 의자 하나의 좌석 넓이
MARGIN = 0.15                      # 좌석 둘레에서 찾을 범위
DMIN, DMAX = 0.6, 2.5              # 사진 거리
WIN_S = 40.0                       # 한 의자는 이 시간(초) 안의 사진만(여러 번 지나가며 쌓인 자세 어긋남 피하기)
STEP_DEG, NMAX = 2.0, 120          # 고른 사진끼리 방향이 이만큼 달라야 · 최대 장 수
VW, VH = 1920, 1440
HS = 0.5                           # 지도는 절반 크기(960×720)에서
VOX = 0.01                         # 투표 칸
TOL_PX = 3                         # 자세 오차를 견디는 화소 여유(절반 크기)


def load_mesh(job, src):
    G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F)
    drop = np.load(os.path.join(src, "visual_drop.npy")); keep = np.flatnonzero(~drop)
    res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8"))
    fl = [s for s in res["sheets"] if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]
    zf = float(fl[0]["d"]) if fl else float(np.percentile(V[:, 2], 1))
    return dict(G=G, V=V, F=F, C=C, c=c[keep], n=n[keep], ar=ar[keep], cf=C[F].mean(1)[keep], keep=keep, zf=zf, res=res)


def find_chairs(M):
    """좌석(바닥 위 36 ~ 56 cm 의 누운 면)을 평면 2 cm 칸으로 모아 이어진 덩어리 하나 = 의자 하나. 길쭉한 것(선반 · 창틀)은 뺌."""
    c, n, ar, zf = M["c"], M["n"], M["ar"], M["zf"]; lv = c[:, 2] - zf
    s = np.flatnonzero((np.abs(n[:, 2]) > 0.7) & (lv > SEAT0) & (lv < SEAT1))
    CE = 0.02; x0, y0 = c[s, 0].min() - 1, c[s, 1].min() - 1; gi = ((c[s, 0] - x0) / CE).astype(int); gj = ((c[s, 1] - y0) / CE).astype(int)
    A = np.zeros((gj.max() + 2, gi.max() + 2)); np.add.at(A, (gj, gi), ar[s]); occ = ndi.binary_closing(A > 0, iterations=1)
    lab, k = ndi.label(occ); out = []
    for q in range(1, k + 1):
        mq = lab[gj, gi] == q; area = float(ar[s][mq].sum())
        if area < SEAT_AMIN: continue
        P = c[s][mq]; zs = float(np.percentile(P[:, 2], 10)); ev = np.sort(np.linalg.eigvalsh(np.cov(P[:, :2].T)))
        if ev[1] > 4 * ev[0]: continue
        lo = np.r_[P[:, :2].min(0) - MARGIN, zf + 0.01]; hi = np.r_[P[:, :2].max(0) + MARGIN, zs - 0.01]
        out.append(dict(id=len(out), center=np.r_[P[:, :2].mean(0), (zf + zs) / 2].round(3).tolist(), box_min=lo.round(3).tolist(), box_max=hi.round(3).tolist(),
                        seat_area=round(area, 3), seat_z=round(zs - zf, 3), too_big=area > SEAT_AMAX))
    return out


def corners(ch):
    lo, hi = np.array(ch["box_min"]), np.array(ch["box_max"])
    return np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])


def spread_deg(az):
    """방위각들이 덮는 호의 크기(도) = 360 - 가장 큰 빈틈."""
    if len(az) < 2: return 0.0
    a = np.sort(np.mod(az, 2 * np.pi)); gaps = np.diff(np.r_[a, a[0] + 2 * np.pi]); return float(np.degrees(2 * np.pi - gaps.max()))


def view_dir(VS, i, ctr):
    d = VS["T"][i][:3, 3] - ctr; return np.arctan2(d[1], d[0]), np.arctan2(d[2], np.linalg.norm(d[:2]))


def pick_frames(VS, ch, win_s=WIN_S, every=3):
    """모든 프레임(every 장마다 하나) 중 범위 가운데가 0.6 ~ 2.5 m 이고 화면 가운데 80 % 안 · 모서리 5개 넘게 화면 안인 것 →
    win_s 초 안에서 보는 방위가 가장 넓게 퍼진 구간 → 그 구간에서 방향이 STEP_DEG 넘게 달라질 때마다 한 장(최대 NMAX)."""
    ctr = np.array(ch["center"]); Q = np.vstack([corners(ch), ctr]); ok = []
    for i in range(1, VS["n"], every):
        T = VS["T"][i]
        if not np.isfinite(T).all() or not os.path.exists(VS["depth"].format(i)): continue      # 깊이가 빠진 프레임 14장
        L = np.linalg.norm(ctr - T[:3, 3])
        if not (DMIN < L < DMAX): continue
        u, v, z = views.project(VS, i, Q); ins = (z > 0.2) & (u > 0) & (v > 0) & (u < VW) & (v < VH)
        if ins[-1] and 0.1 * VW < u[-1] < 0.9 * VW and 0.1 * VH < v[-1] < 0.9 * VH and ins[:-1].sum() >= 5: ok.append(i)
    if not ok: return [], 0.0
    ok = np.array(ok); t = VS["t"][ok]; az = np.array([view_dir(VS, i, ctr)[0] for i in ok]); best = (0, 0, 0.0)
    for a in range(0, len(ok), 5):
        b = np.searchsorted(t, t[a] + win_s); sp = spread_deg(az[a:b])
        if sp > best[2] + 1e-6: best = (a, b, sp)
    a, b, sp = best; sel = []; last = None; print(f"    화면에 들어온 프레임 {len(ok)}장 · 고른 구간 {b - a}장")
    for j in range(a, b):
        d = np.array(view_dir(VS, ok[j], ctr)); p = VS["T"][ok[j]][:3, 3]
        if last is None or np.degrees(np.abs(np.angle(np.exp(1j * (d - last[0]))))).max() > STEP_DEG or np.linalg.norm(p - last[1]) > 0.08: sel.append(int(ok[j])); last = (d, p)
    if len(sel) > NMAX: sel = [sel[i] for i in np.linspace(0, len(sel) - 1, NMAX).round().astype(int)]
    return sel, sp


def bar_map(g, wmin=2.5, wmax=20, lmin=8, dang=8):
    """막대 = 반대 방향 윤곽선 두 줄이 wmin ~ wmax px 간격으로 나란히 달리는 곳(양쪽 가장자리). 한 줄짜리 윤곽(두꺼운 물체 · 벽 모서리)은 안 잡힘.
    LSD 선분마다 안쪽 · 바깥 밝기를 재고, 방향이 dang 도 안으로 같고 겹치는 길이가 짧은 쪽의 절반 넘는 두 선분 사이가 막대 — 두 선분의 '안쪽이 바깥보다 밝다/어둡다'가 같아야 함."""
    L = cv2.createLineSegmentDetector().detect((g * 255).astype(np.uint8))[0]; m = np.zeros_like(g)
    if L is None: return m
    L = L.reshape(-1, 4); a, b = L[:, :2], L[:, 2:]; d = b - a; ln = np.linalg.norm(d, axis=1); ok = ln >= lmin; a, b, d, ln = a[ok], b[ok], d[ok], ln[ok]
    if len(a) < 2: return m
    t = d / ln[:, None]; nrm = np.c_[-t[:, 1], t[:, 0]]; mid = (a + b) / 2; H, W = g.shape
    samp = lambda P: g[np.clip(P[:, 1].round().astype(int), 0, H - 1), np.clip(P[:, 0].round().astype(int), 0, W - 1)]
    sp = np.zeros(len(a)); sm = np.zeros(len(a))
    for f in np.linspace(0.1, 0.9, 5):
        P = a + d * f; sp += samp(P + 2 * nrm); sm += samp(P - 2 * nrm)
    sp /= 5; sm /= 5
    for i in range(len(a)):
        cos = np.abs(t @ t[i]); off = (mid - mid[i]) @ nrm[i]
        cand = np.flatnonzero((cos > np.cos(np.radians(dang))) & (np.abs(off) >= wmin) & (np.abs(off) <= wmax)); cand = cand[cand > i]
        for j in cand:
            s0, s1 = sorted([0.0, (b[i] - a[i]) @ t[i]]); u0, u1 = sorted([(a[j] - a[i]) @ t[i], (b[j] - a[i]) @ t[i]])
            if min(s1, u1) - max(s0, u0) < 0.5 * min(ln[i], ln[j]): continue
            sg = np.sign(off[j]); ci = (sp[i] - sm[i]) * sg
            sj = 1 if (mid[i] - mid[j]) @ nrm[j] > 0 else -1; cj = (sp[j] - sm[j]) * sj
            if ci * cj <= 0 or min(abs(ci), abs(cj)) < 0.04: continue
            lo_, hi_ = max(s0, u0), min(s1, u1); q = np.array([a[i] + t[i] * lo_, a[i] + t[i] * hi_, a[i] + t[i] * hi_ + nrm[i] * off[j], a[i] + t[i] * lo_ + nrm[i] * off[j]])
            cv2.fillConvexPoly(m, q.round().astype(np.int32), 1.0)
    return m


def thin_map(img, roi):
    """사진(RGB 1920×1440)의 roi(영상 좌표) 안의 막대 지도(절반 크기, 0/1)."""
    g = cv2.cvtColor(cv2.resize(img, None, fx=HS, fy=HS, interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2GRAY).astype(np.float32) / 255
    H, W = g.shape; x0, y0, x1, y1 = [int(round(a * HS)) for a in roi]; x0, y0 = max(x0 - 8, 0), max(y0 - 8, 0); x1, y1 = min(x1 + 8, W), min(y1 + 8, H)
    out = np.zeros((H, W), np.float32)
    if x1 - x0 >= 10 and y1 - y0 >= 10: out[y0:y1, x0:x1] = bar_map(g[y0:y1, x0:x1])
    return out


def vote(VS, ch, sel, maps, zf):
    """범위의 1 cm 칸마다: 보인 사진 수, 막대 위인 사진 수, 그 사진들의 방위(20도 칸) 묶음, 원본 LiDAR 점 수."""
    lo, hi = np.array(ch["box_min"]), np.array(ch["box_max"]); lo[2] = max(lo[2], zf + 0.01)
    ax = [np.arange(lo[i] + VOX / 2, hi[i], VOX) for i in range(3)]; X, Y, Z = np.meshgrid(*ax, indexing="ij"); P = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
    seen = np.zeros(len(P), np.int16); pos = np.zeros(len(P), np.int16); bins = np.zeros(len(P), np.int64); dpts = []; ctr = np.array(ch["center"])
    for i in sel:
        mm = ndi.maximum_filter(maps[i], size=2 * TOL_PX + 1); H, W = mm.shape
        u, v, z = views.project(VS, i, P); ui, vi = np.round(u * HS).astype(int), np.round(v * HS).astype(int); ins = (z > 0.2) & (ui >= 0) & (vi >= 0) & (ui < W) & (vi < H)
        D = vtc.read_depth(VS["depth"].format(i)); s = D.shape[1] / VW; du, dv = np.round(u * s).astype(int), np.round(v * s).astype(int)
        din = ins & (du >= 0) & (dv >= 0) & (du < D.shape[1]) & (dv < D.shape[0]); dd = np.full(len(P), np.inf); dd[din] = D[dv[din], du[din]]; dd[dd <= 0] = np.inf
        vis = ins & ~(dd < z - 0.05)                                                  # 앞이 막힌 칸(좌석 · 책상 판 등)은 이 사진에서 안 보인 것
        hit = vis.copy(); hit[vis] = mm[vi[vis], ui[vis]] > 0.5
        seen += vis; pos += hit; b = int(np.degrees(view_dir(VS, i, ctr)[0]) % 360 // 20); bins[hit] |= (1 << b)
        fx, fy, cx, cy = VS["K"][i] * s; jj, ii = np.nonzero(D > 0); dz = D[jj, ii]; T = VS["T"][i]
        Pc = np.c_[(ii - cx) * dz / fx, (jj - cy) * dz / fy, dz] @ T[:3, :3].T + T[:3, 3]; dpts.append(Pc[(Pc >= lo).all(1) & (Pc <= hi).all(1)])
    nb = np.array([bin(int(b)).count("1") for b in bins])
    dp = np.vstack(dpts) if dpts else np.zeros((0, 3)); dcount = np.zeros(len(P), np.int32)
    if len(dp): dcount = np.bincount(cKDTree(P).query(dp, distance_upper_bound=VOX)[1], minlength=len(P) + 1)[:len(P)]
    return dict(P=P, shape=np.array(X.shape), seen=seen, pos=pos, nbins=nb, dcount=dcount)


def plan_png(M, chairs, path):
    c, zf = M["c"], M["zf"]; lv = c[:, 2] - zf; s = 100; x0, y0 = c[:, 0].min(), c[:, 1].min(); Wd, Hd = int((c[:, 0].max() - x0) * s) + 1, int((c[:, 1].max() - y0) * s) + 1
    img = np.full((Hd, Wd, 3), 255, np.uint8); m = (lv > 0.05) & (lv < 1.2); img[((c[m, 1] - y0) * s).astype(int), ((c[m, 0] - x0) * s).astype(int)] = (150, 150, 150)
    img = np.ascontiguousarray(img[::-1])
    for ch in chairs:
        lo, hi = ch["box_min"], ch["box_max"]; col = (0, 0, 255) if ch["too_big"] else (0, 140, 0); Y = lambda y: Hd - 1 - int((y - y0) * s)
        cv2.rectangle(img, (int((lo[0] - x0) * s), Y(lo[1])), (int((hi[0] - x0) * s), Y(hi[1])), col, 2)
        cv2.putText(img, str(ch["id"]), (int((lo[0] - x0) * s), Y(hi[1]) - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    cv2.imwrite(path, img)


if __name__ == "__main__":
    os.environ.pop("S2S_FRAME_SHIFT", None)                                           # 줄 번호는 자세 · 깊이 기준, 사진 밀림은 views.VSHIFT 로
    args = [a for a in sys.argv[1:] if not a.startswith("--")]; job, src, out = args[:3]
    opt = lambda k, d: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), d)
    dump = opt("dump", None); stage = opt("stage", "all"); t0 = time.time()
    if dump: os.makedirs(dump, exist_ok=True)
    M = load_mesh(job, src); cam = vtc.cameras(job); VS = views.load(job, cam); chairs = find_chairs(M)
    want = [int(x) for x in opt("chair", "").split(",") if x] or [ch["id"] for ch in chairs]
    for ch in chairs:
        if ch["id"] not in want: continue
        sel, sp = pick_frames(VS, ch); ch["frames"] = sel; ch["spread_deg"] = round(sp, 1)
        print(f"  #{ch['id']} 가운데 {np.round(ch['center'][:2], 2).tolist()} 좌석 {ch['seat_area']} m² · 사진 {len(sel)}장 퍼짐 {ch['spread_deg']}도 ({VS['t'][sel[0]] - VS['t'][0]:.0f} ~ {VS['t'][sel[-1]] - VS['t'][0]:.0f}초)" if sel else f"  #{ch['id']} 사진 없음")
    print(f"의자 {len(chairs)}개 · {time.time() - t0:.0f}초")
    if dump:
        json.dump(chairs, open(os.path.join(dump, "chairs.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        plan_png(M, chairs, os.path.join(dump, "plan.png"))
    if stage == "chairs": sys.exit()
    for ch in [c_ for c_ in chairs if c_["id"] in want and len(c_.get("frames", [])) >= 6]:
        t1 = time.time(); sel = ch["frames"]; imgs = vtc.read_frames_exact(VS["video"], [i + views.VSHIFT for i in sel]); maps = {}
        for i in sel:
            u, v, z = views.project(VS, i, corners(ch)); maps[i] = thin_map(imgs[i + views.VSHIFT], (u.min(), v.min(), u.max(), v.max()))
        Vt = vote(VS, ch, sel, maps, M["zf"]); r = Vt["pos"] / np.maximum(Vt["seen"], 1)
        print(f"  의자 #{ch['id']}: 사진 {len(sel)}장 · 칸 {len(Vt['P'])} · 비율 가운데값 {np.median(r[Vt['seen'] >= 6]):.2f} · {time.time() - t1:.0f}초")
        if dump:
            d = os.path.join(dump, f"chair{ch['id']}"); os.makedirs(d, exist_ok=True); np.savez(os.path.join(d, "vote.npz"), frames=np.array(sel), **Vt)
            for i in sel[:: max(len(sel) // 4, 1)][:4]:
                im = imgs[i + views.VSHIFT]; cv2.imwrite(os.path.join(d, f"map_{i}.jpg"), np.hstack([cv2.cvtColor(cv2.resize(im, None, fx=HS, fy=HS), cv2.COLOR_RGB2BGR), cv2.cvtColor((maps[i] * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)]))
