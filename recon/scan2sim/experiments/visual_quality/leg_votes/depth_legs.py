"""의자 다리를 원본 LiDAR 점으로 세우기 (RESULT.md 의 다음 후보 1 — 사용자 "1번 먼저 하자").
python depth_legs.py <작업> <vt 출력(바탕)> <새 출력> [--chair=i,j] [--dump=<폴더>] [--dry]
1) 의자가 화면에 들어온 프레임 전부(2장마다)를 지나간 회차(3초 넘게 끊기면 새 회차)로 나눔.
2) 회차마다 신뢰도 1 이상 깊이 점을 펴서, 의자 둘레의 지금 메쉬에 ICP 로 맞춤(여러 번 지나가며 쌓인 자세 어긋남 ~3 cm 을 회차마다 지움).
3) 맞춘 점을 1 cm 칸에 모음 — 남기는 칸 = 점 MINPTS 개 넘고 두 회차 넘게 본 칸(한 회차만 본 칸은 점이 많을 때만).
4) 좌석 밑 띠(바닥 위 3 cm ~ 좌석 밑 2 cm)의 남은 칸을 이어진 덩어리로 묶고, 위아래로 길쭉한 덩어리 = 다리. 높이 1 cm 마다 가운데를 이어 중심선 → 여덟모 관.
5) 색은 사진에서(그 점이 보인 프레임들 — 깊이가 맞는 것만 — 의 가운데값). 있던 메쉬는 지우지 않고, 점이 없는 곳에 다리를 지어내지 않는다."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, open3d as o3d, vtc, views
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
from leg_votes import load_mesh, find_chairs, corners, DMIN, DMAX, VW, VH

VOX, PAD = 0.01, 0.10          # 칸 · 범위를 넓히는 폭(ICP 에 둘레가 필요)
GAP_S = 3.0                     # 회차 나누기
MINPTS, MINPASS, SOLO = 5, 2, 15
ZLO, ZTOP = 0.03, 0.02          # 띠: 바닥 위 ZLO ~ 좌석 밑 ZTOP
LEG_MINZ = 0.10                 # 다리로 인정하는 높이 폭
R_MIN, R_MAX = 0.007, 0.015


def chair_frames(VS, ch, every=2):
    ctr = np.array(ch["center"]); out = []
    for i in range(1, VS["n"], every):
        if not os.path.exists(VS["depth"].format(i)): continue
        if not (DMIN < np.linalg.norm(ctr - VS["T"][i][:3, 3]) < DMAX): continue
        u, v, z = views.project(VS, i, ctr[None])
        if z[0] > 0.2 and 0 < u[0] < VW and 0 < v[0] < VH: out.append(i)
    t = VS["t"][out]; cut = np.flatnonzero(np.diff(t) > GAP_S) + 1
    return [list(map(int, p)) for p in np.split(np.array(out), cut) if len(p) >= 3]


def frame_points(VS, i, lo, hi):
    D = vtc.read_depth(VS["depth"].format(i)); cf = cv2.imread(VS["conf"].format(i), cv2.IMREAD_UNCHANGED); s = D.shape[1] / VW; fx, fy, cx, cy = VS["K"][i] * s; T = VS["T"][i]
    Dn = np.where(D > 0, D, np.nan); k3 = np.ones((3, 3), np.uint8)
    dmin = cv2.erode(np.nan_to_num(Dn, nan=99.0), k3); dmax = cv2.dilate(np.nan_to_num(Dn, nan=0.0), k3)
    flying = (D - dmin > 0.03) & (dmax - D > 0.03)                                      # 떠 있는 점: 가는 것 가장자리의 화소에 앞(다리) · 뒤(배경)의 중간 깊이가 찍힌 것 — 이웃의 가장 가까운 · 먼 깊이 둘 다와 3 cm 넘게 다름
    jj, ii = np.nonzero((D > 0) & ~flying & ((cf >= 1) if cf is not None else True)); dz = D[jj, ii]
    Q = np.c_[(ii - cx) * dz / fx, (jj - cy) * dz / fy, dz] @ T[:3, :3].T + T[:3, 3]; return Q[(Q >= lo).all(1) & (Q <= hi).all(1)]


def grid_align(pass_pts, lo, hi, zf, sxy=4, sz=3, minpts=2000, min_overlap=0.3, ref=None):
    """회차끼리 맞춤(ICP 대신): 회차마다 1 cm 칸의 '점 2개 넘음' 지도(바닥 위 3 cm 넘는 곳 — 바닥은 뺌) → 점이 가장 많은 회차를 기준으로,
    다른 회차를 x · y ±sxy cm, z ±sz cm 를 1 cm 마다 다 밀어 보고 겹침(같이 찬 칸 / 그 회차의 찬 칸)이 가장 큰 자리. 겹침이 min_overlap 아래면 안 씀.
    (ICP 는 의자 둘레의 책상 · 옆 의자 면에 끌려 15 ~ 20 cm 미끄러졌다 — 다 밀어 보기는 미끄러질 수 없다.)  → (회차마다 이동 벡터 또는 None, 겹침)"""
    lo2 = lo.copy(); lo2[2] = zf + 0.03; shp = np.ceil((hi - lo2) / VOX).astype(int)
    def occ(P):
        I = np.floor((P - lo2) / VOX).astype(int); ok = (I >= 0).all(1) & (I < shp).all(1); g = np.zeros(shp, np.int32); np.add.at(g, tuple(I[ok].T), 1); return g >= 2
    G = [occ(P) for P in pass_pts]
    if isinstance(ref, np.ndarray):                                                     # 기준 = 지금 메쉬 면(1 칸 넓힘): 겹침 = 회차의 찬 칸 중 메쉬 면 1 cm 안인 비율
        R = ndi.binary_dilation(occ(np.repeat(ref, 2, 0)), iterations=1); ref = -1
    else:
        ref = int(np.argmax([len(P) for P in pass_pts])) if ref is None else ref; R = G[ref]
    out, fits = [], []
    for k, g in enumerate(G):
        if k == ref: out.append(np.zeros(3)); fits.append(1.0); continue
        if len(pass_pts[k]) < minpts or g.sum() == 0: out.append(None); fits.append(0.0); continue
        best = (-1, None)
        for dx in range(-sxy, sxy + 1):
            for dy in range(-sxy, sxy + 1):
                for dz in range(-sz, sz + 1):
                    s = (np.roll(g, (dx, dy, dz), (0, 1, 2)) & R).sum() / g.sum()
                    if s > best[0]: best = (s, np.array([dx, dy, dz]) * VOX)
        z0 = (g & R).sum() / g.sum()
        out.append(best[1] if best[0] >= min_overlap else None); fits.append(float(best[0])); print(f"    회차 {k}: 겹침 {z0:.2f} → {best[0]:.2f} (이동 {np.round(100 * best[1]).tolist()} cm)")
    return out, fits


BODY_Z = 0.25                   # 회차 맞춤은 바닥 위 이 높이 넘는 것(좌석 · 등받이 · 팔걸이)만 — 바닥이 맞춤을 끌고 가지 않게, 의자가 회차 사이에 움직였어도 의자에 맞게


def align(P, ref, refn):
    """회차 점 → 지금 메쉬의 의자 몸(면 가운데 · 법선)으로 점-면 ICP. 바뀐 만큼 6 cm · 6도 안이고 겹침 0.3 넘을 때만 씀 → (T, 겹침, 씀?)"""
    if len(P) < 200 or len(ref) < 50: return np.eye(4), 0.0, False
    a = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)); b = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(ref)); b.normals = o3d.utility.Vector3dVector(refn)
    a = a.voxel_down_sample(0.01); r = o3d.pipelines.registration.registration_icp(a, b, 0.04, np.eye(4), o3d.pipelines.registration.TransformationEstimationPointToPlane())
    T = np.asarray(r.transformation); ang = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1)))
    ok = np.linalg.norm(T[:3, 3]) < 0.06 and ang < 6 and r.fitness > 0.3
    return T, float(r.fitness), bool(ok)


def legs_from_slices(keep, lo, zf, ch, blob_max=0.045, link=0.02, skip=3, top_reach=0.12, foot=0.05):
    """높이 1 cm 마다 단면의 남은 칸을 2D 로 묶어 작은 점(폭 blob_max 아래)만 마디로 → 위아래로 link(빈 층은 skip 층까지) 안의 마디끼리 이어 줄.
    다리 = 높이 LEG_MINZ 넘게 이어진 줄이고, 위 끝이 좌석 밑 top_reach 안 · 좌석 자리(+foot) 안. 넓은 단면(좌석 옆면 · 판 · 상자)은 마디가 안 되어 빠짐.
    좌석 자리는 box(좌석 둘레 + MARGIN) 에서 MARGIN 을 뺀 것."""
    from leg_votes import MARGIN
    sl = keep.shape[2]; nodes = []                                                     # (층, x, y, 반지름)
    for k in range(sl):
        lab, n = ndi.label(keep[:, :, k], structure=np.ones((3, 3)))
        for q in range(1, n + 1):
            I = np.argwhere(lab == q); P = lo[:2] + (I + 0.5) * VOX
            if np.ptp(P[:, 0]) <= blob_max and np.ptp(P[:, 1]) <= blob_max: nodes.append((k, *P.mean(0), np.sqrt(((P - P.mean(0)) ** 2).sum(1).mean()) if len(P) > 1 else 0))
    nodes = np.array(nodes) if nodes else np.zeros((0, 4)); chains = []; used = np.zeros(len(nodes), bool)
    by = {k: np.flatnonzero(nodes[:, 0] == k) for k in range(sl)}
    for s in np.argsort(-nodes[:, 0]):                                                  # 위에서부터 아래로 따라감
        if used[s]: continue
        ch_ = [s]; used[s] = True; cur = s
        while True:
            nxt = None
            for g in range(1, skip + 2):
                k = int(nodes[cur, 0]) - g
                if k < 0: break
                c_ = [j for j in by.get(k, []) if not used[j]]
                if c_:
                    d = np.hypot(nodes[c_, 1] - nodes[cur, 1], nodes[c_, 2] - nodes[cur, 2]); j = int(np.argmin(d))
                    if d[j] <= link * g: nxt = c_[j]; break
            if nxt is None: break
            ch_.append(nxt); used[nxt] = True; cur = nxt
        chains.append(ch_)
    sx0, sy0 = np.array(ch["box_min"][:2]) + MARGIN - foot; sx1, sy1 = np.array(ch["box_max"][:2]) - MARGIN + foot; seat_top = zf + ch["seat_z"]; out = []
    for c_ in chains:
        N = nodes[c_]; z = lo[2] + (N[:, 0] + 0.5) * VOX
        if z.max() - z.min() < LEG_MINZ: continue
        tx, ty = N[0, 1], N[0, 2]
        if seat_top - z.max() > top_reach or not (sx0 <= tx <= sx1 and sy0 <= ty <= sy1): continue
        line = np.c_[N[:, 1:3], z][::-1]; w = np.ones(3) / 3
        if len(line) >= 3: line[1:-1, :2] = np.c_[np.convolve(line[:, 0], w, "valid"), np.convolve(line[:, 1], w, "valid")]
        out.append(dict(line=line, r=float(np.clip(np.median(N[:, 3]) + VOX / 2, R_MIN, R_MAX)), n=len(c_), zspan=float(z.max() - z.min())))
    return out


def merge_legs(legs, keep, cnt, lo, near=0.04, common=5, band=0.03):
    """한 다리에서 줄이 3 ~ 4개 나란히 나온 것을 하나로: 같은 높이에서 평균 near 안으로 common 층 넘게 붙어 다니는 줄끼리 묶고(합집합),
    묶음마다 층별로 그 줄들의 band 안에 있는 남은 칸을 점 수로 무게 매긴 가운데 → 중심선 하나."""
    n = len(legs); par = list(range(n)); f = lambda a: a if par[a] == a else f(par[a])
    zk = [{round(p[2], 3): p[:2] for p in L["line"]} for L in legs]
    for a in range(n):
        for b in range(a + 1, n):
            zs = set(zk[a]) & set(zk[b])
            if len(zs) >= common and np.mean([np.linalg.norm(zk[a][z] - zk[b][z]) for z in zs]) < near: par[f(a)] = f(b)
    groups = {}
    for a in range(n): groups.setdefault(f(a), []).append(a)
    I = np.argwhere(keep); P = lo + (I + 0.5) * VOX; w = cnt.reshape(keep.shape)[tuple(I.T)].astype(float); out = []
    for g in groups.values():
        pts = {}
        for a in g:
            for z, xy in zk[a].items(): pts.setdefault(z, []).append(xy)
        line = []
        for z in sorted(pts):
            c0 = np.mean(pts[z], 0); m = (np.abs(P[:, 2] - z) < VOX / 2) & (np.hypot(P[:, 0] - c0[0], P[:, 1] - c0[1]) < band)
            line.append([*((P[m, :2] * w[m, None]).sum(0) / w[m].sum() if m.any() else c0), z])
        L = dict(legs[max(g, key=lambda a: legs[a]["n"])]); L.update(line=np.array(line), n=sum(legs[a]["n"] for a in g), merged=len(g), zspan=float(np.ptp(np.array(line)[:, 2]))); out.append(L)
    return out


def finish_leg(L, M, ch, zf, reach_up=0.12, reach_dn=0.10, wheel_r=0.08):
    """다리 줄 다듬기(설계 5번): x(z) · y(z) 를 2차 곡선으로 맞춰 매끈하게(맞춘 오차 1.5 cm 넘으면 원래 줄 유지) →
    위 끝은 좌석 밑(좌석 높이 - 1 cm)까지 곡선을 따라 늘림(틈 reach_up 안일 때) →
    아래 끝은 바퀴(바닥 위 3 ~ 12 cm 의 메쉬 면, 수평 wheel_r 안 가장 가까운 것)가 있으면 그 위까지, 없으면 곡선을 따라 바닥 위 ZLO 까지(틈 reach_dn 안일 때)."""
    P = L["line"]; z = P[:, 2]; zt = zf + ch["seat_z"] - 0.01; zb = zf + ZLO
    inl = np.ones(len(z), bool)                                                         # 튀는 층은 빼며 맞춤: 맞추고 → 1.5 cm 넘게 벗어난 층 빼고 → 다시(3번)
    for _ in range(3):
        cx, cy = np.polyfit(z[inl], P[inl, 0], 2), np.polyfit(z[inl], P[inl, 1], 2); res = np.hypot(np.polyval(cx, z) - P[:, 0], np.polyval(cy, z) - P[:, 1]); inl = res < 0.015
        if inl.sum() < 5: break
    err = float(np.median(res[inl])) if inl.any() else 1.0; L["inlier"] = round(float(inl.mean()), 2)
    smooth = inl.mean() >= 0.6 and err < 0.01; f = (lambda zz: np.c_[np.polyval(cx, zz), np.polyval(cy, zz), zz]) if smooth else None
    top, bot = z.max(), z.min(); z1 = zt if zt - top <= reach_up else top
    c = M["c"]; lv = c[:, 2] - zf; wm = (lv > 0.03) & (lv < 0.12); wheel = None
    if f is not None: pb = f(np.array([bot]))[0]
    else: pb = P[np.argmin(z)]
    if wm.any():
        d = np.hypot(c[wm, 0] - pb[0], c[wm, 1] - pb[1]); j = int(np.argmin(d))
        if d[j] < wheel_r and bot - c[wm][j, 2] < reach_dn + 0.05: wheel = c[wm][j]
    z0 = wheel[2] + 0.02 if wheel is not None else (zb if bot - zb <= reach_dn else bot)
    if smooth:
        line = f(np.arange(z0, z1 + 1e-6, VOX))
        if wheel is not None:                                                            # 곡선 끝에서 바퀴 위로 휘어 들어감(마지막 4 cm)
            k = np.flatnonzero(line[:, 2] < bot); w = np.clip((bot - line[k, 2]) / max(bot - z0, 1e-3), 0, 1)[:, None]; line[k, :2] = line[k, :2] * (1 - w) + wheel[None, :2] * w
    else:
        line = P.copy()
        if z1 > top: line = np.vstack([line, line[-1] + [0, 0, z1 - top]])
        if z0 < bot: line = np.vstack([np.r_[wheel[:2] if wheel is not None else line[0, :2], z0], line])
    L.update(line=line, smooth=bool(smooth), fit_err_cm=round(100 * float(err), 2), to_wheel=wheel is not None, zspan=float(np.ptp(line[:, 2]))); return L


def tube(line, r, col, ev, ef, ec, base):
    ang = np.arange(8) * np.pi / 4; rings = []
    for j in range(len(line)):
        d = line[min(j + 1, len(line) - 1)] - line[max(j - 1, 0)]; d = d / max(np.linalg.norm(d), 1e-9); a = np.cross(d, [1.0, 0, 0]); a = a / np.linalg.norm(a) if np.linalg.norm(a) > 1e-6 else np.array([0, 1.0, 0]); b = np.cross(d, a)
        rings.append(line[j] + np.cos(ang)[:, None] * a * r + np.sin(ang)[:, None] * b * r)
    V = np.vstack(rings); i = np.arange(8); jn = (i + 1) % 8; F = []
    for s in range(len(line) - 1): o = s * 8; F += [np.c_[o + i, o + jn, o + jn + 8], np.c_[o + i, o + jn + 8, o + i + 8]]
    ev.append(V); ef.append(np.vstack(F) + base); ec.append(np.repeat(col, 8, 0) if np.ndim(col) == 2 else np.tile(col, (len(V), 1))); return base + len(V)      # 점마다 색이면 고리마다 그 색


def leg_color(VS, line, frames, imgs, M, smooth_cm=5, blend_cm=4):
    """다리 색을 높이마다(중심선 점마다): 그 점이 보인 프레임(깊이가 맞는 것 — 앞이 안 막힘)의 사진 색 가운데값 → 사용자: "색상이 거의 단일 색상인데, 그라데이션 · 블러로 이질감을 줄여야".
    ① 점마다 색(못 본 점은 이웃 점에서 끼워 넣음) ② 위아래로 smooth_cm 창으로 흐리게(블러) ③ 위 끝 · 아래 끝 blend_cm 는 그 자리의 메쉬 색(좌석 · 바퀴)으로 서서히 섞음.
    → 점마다 색 (N, 3) 0 ~ 1 sRGB, 하나도 못 보면 None."""
    N = len(line); acc = [[] for _ in range(N)]
    for i in frames:
        if i + views.VSHIFT not in imgs: continue
        u, v, z = views.project(VS, i, line); D = vtc.read_depth(VS["depth"].format(i)); s = D.shape[1] / VW
        du, dv = (u * s).astype(int), (v * s).astype(int); ok = (z > 0.2) & (u >= 0) & (v >= 0) & (u < VW) & (v < VH) & (du >= 0) & (dv >= 0) & (du < D.shape[1]) & (dv < D.shape[0])
        ok[ok] &= np.abs(D[dv[ok], du[ok]] - z[ok]) < 0.04
        im = imgs[i + views.VSHIFT]
        for j in np.flatnonzero(ok): acc[j].append(im[int(v[j]), int(u[j])])
    have = np.array([len(a) > 0 for a in acc])
    if not have.any(): return None
    col = np.zeros((N, 3)); col[have] = [np.median(a, 0) / 255.0 for a in acc if len(a)]
    idx = np.arange(N)
    for c in range(3): col[~have, c] = np.interp(idx[~have], idx[have], col[have, c])
    k = max(int(round(smooth_cm / 100 / VOX)), 1); ker = np.ones(k) / k
    col = np.stack([np.convolve(np.pad(col[:, c], (k // 2, k - 1 - k // 2), mode="edge"), ker, "valid") for c in range(3)], 1)
    T = cKDTree(M["c"]); nb = int(round(blend_cm / 100 / VOX))
    for end, rng_ in ((0, range(min(nb, N))), (N - 1, range(N - 1, max(N - 1 - nb, -1), -1))):
        d, j = T.query(line[end], k=20, distance_upper_bound=0.05); j = j[np.isfinite(d)]
        if not len(j): continue
        mc = np.median(M["cf"][j], 0)
        for t, q in enumerate(rng_): w = 1 - (t + 0.5) / max(nb, 1); col[q] = col[q] * (1 - w) + mc * w
    return col


if __name__ == "__main__":
    os.environ.pop("S2S_FRAME_SHIFT", None)
    args = [a for a in sys.argv[1:] if not a.startswith("--")]; job, src, out = args[:3]
    opt = lambda k, d: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), d); dump = opt("dump", None); t0 = time.time()
    M = load_mesh(job, src); cam = vtc.cameras(job); VS = views.load(job, cam); chairs = find_chairs(M); zf = M["zf"]
    want = [int(x) for x in opt("chair", "").split(",") if x] or [c["id"] for c in chairs]
    ev, ef, ec, base, made = [], [], [], 0, []
    for ch in [c for c in chairs if c["id"] in want]:
        t1 = time.time(); lo = np.array(ch["box_min"]) - PAD; hi = np.array(ch["box_max"]) + PAD; lo[2] = zf - 0.05; hi[2] = zf + ch["seat_z"] + 0.15
        sel = (M["c"] >= lo).all(1) & (M["c"] <= hi).all(1) & (M["c"][:, 2] > zf + BODY_Z); ref, refn = M["c"][sel], M["n"][sel]
        passes = chair_frames(VS, ch); lob = np.array(ch["box_min"]); hib = np.array(ch["box_max"]); lob[2] = zf + ZLO; hib[2] = zf + ch["seat_z"] - ZTOP
        shape = np.ceil((hib - lob) / VOX).astype(int); cnt = np.zeros(shape.prod(), np.int32); npass = np.zeros(shape.prod(), np.int16); info = []; pass_pts = []
        for p in passes:
            pass_pts.append(np.vstack([frame_points(VS, i, lo, hi) for i in p]))
        rf = opt("ref", "none"); mref = M["c"][(M["c"] >= lo).all(1) & (M["c"] <= hi).all(1)]          # 기본은 맞춤 안 함: 메쉬에 1 cm 씩 밀어 봐도 겹침이 거의 안 늘었다(0.19 → 0.20 등) = 회차가 이미 1 cm 안으로 맞음
        if rf == "none": shifts, fits = [np.zeros(3)] * len(pass_pts), [1.0] * len(pass_pts)
        else: shifts, fits = grid_align(pass_pts, lo, hi, zf, ref=mref if rf == "mesh" else int(rf), min_overlap=0.5 if rf == "mesh" else 0.3)
        for p, P, sh, ft in zip(passes, pass_pts, shifts, fits):
            used = sh is not None
            info.append(dict(frames=len(p), points=len(P), t=round(float(VS["t"][p[0]] - VS["t"][0]), 1), shift_cm=(np.round(100 * sh, 1).tolist() if used else None), overlap=round(ft, 2), used=used))
            if not used: continue                                                       # 못 맞춘 회차는 안 씀(어긋난 점이 다리를 두 겹 · 구불구불하게 만듦)
            P = P + sh
            I = np.floor((P - lob) / VOX).astype(int); ok = (I >= 0).all(1) & (I < shape).all(1); f = np.ravel_multi_index(I[ok].T, shape); c_ = np.bincount(f, minlength=len(cnt))
            cnt += c_; npass += c_ >= 2
        keep = ((cnt >= MINPTS) & (npass >= MINPASS)) | (cnt >= SOLO); keep = keep.reshape(shape)
        raw = legs_from_slices(keep, lob, zf, ch); legs = [finish_leg(L, M, ch, zf) for L in merge_legs(raw, keep, cnt, lob)]
        legs = [finish_leg(L, M, ch, zf) for L in merge_legs(legs, keep, cnt, lob, near=0.05, common=3)]      # 매끈하게 맞춘 곡선끼리 한 번 더(곡선이 고르니 붙어 다니는지가 또렷함)
        allf = sorted(i for p in passes for i in p)
        pick = allf[:: max(len(allf) // 30, 1)]; imgs = vtc.read_frames_exact(VS["video"], [i + views.VSHIFT for i in pick])
        for L in legs:
            col = leg_color(VS, L["line"], pick, imgs, M); L["col"] = col if col is not None else np.tile([0.6, 0.6, 0.6], (len(L["line"]), 1))
            base = tube(L["line"], L["r"], L["col"], ev, ef, ec, base)
            made.append(dict(chair=ch["id"], center=np.round(L["line"].mean(0), 3).tolist(), normal=[1.0, 0.0, 0.0], zspan_cm=round(100 * L["zspan"], 1), radius_cm=round(100 * L["r"], 2), vox=L["n"], smooth=L["smooth"], fit_err_cm=L["fit_err_cm"], to_wheel=L["to_wheel"], merged=L.get("merged", 1), inlier=L.get("inlier"), color_mean=np.round(L["col"].mean(0), 3).tolist()))
        print(f"  의자 #{ch['id']}: 회차 {len(passes)}(프레임 {len(allf)}) · 맞춘 회차 {sum(x['used'] for x in info)} (이동 cm {[x['shift_cm'] for x in info if x['used']]}) · 남은 칸 {keep.sum()} → 줄 {len(raw)} → 다리 {len(legs)}개 {[round(100 * L['zspan']) for L in legs]} cm (매끈 {sum(L['smooth'] for L in legs)} · 바퀴까지 {sum(L['to_wheel'] for L in legs)}) · {time.time() - t1:.0f}초")
        if dump:
            d = os.path.join(dump, f"chair{ch['id']}"); os.makedirs(d, exist_ok=True)
            np.savez(os.path.join(d, "depth_legs.npz"), keep_pts=lob + (np.argwhere(keep) + 0.5) * VOX, frames=np.array(pick), lines=np.vstack([np.c_[L["line"], np.full(len(L["line"]), j)] for j, L in enumerate(legs)]) if legs else np.zeros((0, 4)))
            json.dump(info, open(os.path.join(d, "passes.json"), "w"), indent=1)
    print(f"다리 {len(made)}개 · {time.time() - t0:.0f}초")
    if "--dry" in sys.argv: sys.exit()
    if os.path.isdir(out): shutil.rmtree(out)
    shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
    if ev: np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32))
    res["depth_legs"] = made; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
