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
    jj, ii = np.nonzero((D > 0) & ((cf >= 1) if cf is not None else True)); dz = D[jj, ii]
    Q = np.c_[(ii - cx) * dz / fx, (jj - cy) * dz / fy, dz] @ T[:3, :3].T + T[:3, 3]; return Q[(Q >= lo).all(1) & (Q <= hi).all(1)]


def align(P, ref, refn):
    """회차 점 → 지금 메쉬(면 가운데 · 법선)로 점-면 ICP. 바뀐 만큼이 작을 때만(5 cm · 5도 안) 씀."""
    if len(P) < 200: return np.eye(4), 0.0
    a = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)); b = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(ref)); b.normals = o3d.utility.Vector3dVector(refn)
    a = a.voxel_down_sample(0.01); r = o3d.pipelines.registration.registration_icp(a, b, 0.04, np.eye(4), o3d.pipelines.registration.TransformationEstimationPointToPlane())
    T = np.asarray(r.transformation); ang = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1)))
    return (T, r.fitness) if np.linalg.norm(T[:3, 3]) < 0.05 and ang < 5 else (np.eye(4), -r.fitness)


def legs_from_mask(keep, lo, shape, zf, seat_z):
    """남은 칸 → 이어진 덩어리 → 높이 1 cm 마다 가운데를 이은 중심선. 위아래로 LEG_MINZ 넘게 뻗은 것만."""
    lab, k = ndi.label(keep, structure=np.ones((3, 3, 3))); out = []
    for q in range(1, k + 1):
        I = np.argwhere(lab == q); P = lo + (I + 0.5) * VOX; z0, z1 = P[:, 2].min(), P[:, 2].max()
        if z1 - z0 < LEG_MINZ: continue
        if np.ptp(P[:, 0]) > 0.25 or np.ptp(P[:, 1]) > 0.25: continue                       # 판처럼 넓은 것(좌석 밑판 · 상자)은 다리 아님
        cl = []; rr = []
        for z in np.arange(z0, z1 + 1e-6, VOX):
            s = P[np.abs(P[:, 2] - z) < VOX / 2]
            if len(s): cl.append([*s[:, :2].mean(0), z]); rr.append(np.sqrt(((s[:, :2] - s[:, :2].mean(0)) ** 2).sum(1).mean()) if len(s) > 1 else 0)
        cl = np.array(cl); w = np.ones(5) / 5
        if len(cl) >= 5: cl[2:-2, :2] = np.c_[np.convolve(cl[:, 0], w, "valid"), np.convolve(cl[:, 1], w, "valid")]
        out.append(dict(line=cl, r=float(np.clip(np.median(rr) + VOX / 2, R_MIN, R_MAX)), n=len(I), zspan=float(z1 - z0)))
    return out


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
    keep_ = []                                                                          # 같은 다리가 두세 줄로 나온 것: 긴 줄부터 두고, 같은 높이에서 2.5 cm 안으로 절반 넘게 겹치는 줄은 버림
    for L in sorted(out, key=lambda L: -L["zspan"]):
        dup = False
        for K in keep_:
            zs = np.intersect1d(np.round(L["line"][:, 2], 3), np.round(K["line"][:, 2], 3))
            if len(zs) == 0: continue
            a = {round(p[2], 3): p[:2] for p in L["line"]}; b = {round(p[2], 3): p[:2] for p in K["line"]}
            if np.mean([np.linalg.norm(a[z] - b[z]) < 0.025 for z in zs]) * len(zs) > 0.5 * len(L["line"]): dup = True; break
        if not dup: keep_.append(L)
    return keep_


def finish_leg(L, M, ch, zf, reach_up=0.12, reach_dn=0.10, wheel_r=0.08):
    """다리 줄 다듬기(설계 5번): x(z) · y(z) 를 2차 곡선으로 맞춰 매끈하게(맞춘 오차 1.5 cm 넘으면 원래 줄 유지) →
    위 끝은 좌석 밑(좌석 높이 - 1 cm)까지 곡선을 따라 늘림(틈 reach_up 안일 때) →
    아래 끝은 바퀴(바닥 위 3 ~ 12 cm 의 메쉬 면, 수평 wheel_r 안 가장 가까운 것)가 있으면 그 위까지, 없으면 곡선을 따라 바닥 위 ZLO 까지(틈 reach_dn 안일 때)."""
    P = L["line"]; z = P[:, 2]; zt = zf + ch["seat_z"] - 0.01; zb = zf + ZLO
    cx, cy = np.polyfit(z, P[:, 0], 2), np.polyfit(z, P[:, 1], 2); err = np.hypot(np.polyval(cx, z) - P[:, 0], np.polyval(cy, z) - P[:, 1]).max()
    smooth = err < 0.015; f = (lambda zz: np.c_[np.polyval(cx, zz), np.polyval(cy, zz), zz]) if smooth else None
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
    ev.append(V); ef.append(np.vstack(F) + base); ec.append(np.tile(col, (len(V), 1))); return base + len(V)


def leg_color(VS, line, frames, imgs):
    """중심선 점들을 사진에 비춰, 깊이가 맞는(앞이 안 막힌) 프레임의 색 가운데값(0 ~ 1, sRGB)."""
    cs = []
    for i in frames:
        if i + views.VSHIFT not in imgs: continue
        u, v, z = views.project(VS, i, line); D = vtc.read_depth(VS["depth"].format(i)); s = D.shape[1] / VW
        du, dv = (u * s).astype(int), (v * s).astype(int); ok = (z > 0.2) & (u >= 0) & (v >= 0) & (u < VW) & (v < VH) & (du < D.shape[1]) & (dv < D.shape[0])
        ok[ok] &= np.abs(D[dv[ok], du[ok]] - z[ok]) < 0.04
        if ok.any(): cs.append(imgs[i + views.VSHIFT][v[ok].astype(int), u[ok].astype(int)])
    return np.median(np.vstack(cs), 0) / 255.0 if cs else None


if __name__ == "__main__":
    os.environ.pop("S2S_FRAME_SHIFT", None)
    args = [a for a in sys.argv[1:] if not a.startswith("--")]; job, src, out = args[:3]
    opt = lambda k, d: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), d); dump = opt("dump", None); t0 = time.time()
    M = load_mesh(job, src); cam = vtc.cameras(job); VS = views.load(job, cam); chairs = find_chairs(M); zf = M["zf"]
    want = [int(x) for x in opt("chair", "").split(",") if x] or [c["id"] for c in chairs]
    ev, ef, ec, base, made = [], [], [], 0, []
    for ch in [c for c in chairs if c["id"] in want]:
        t1 = time.time(); lo = np.array(ch["box_min"]) - PAD; hi = np.array(ch["box_max"]) + PAD; lo[2] = zf - 0.05; hi[2] = zf + ch["seat_z"] + 0.15
        sel = (M["c"] >= lo).all(1) & (M["c"] <= hi).all(1); ref, refn = M["c"][sel], M["n"][sel]
        passes = chair_frames(VS, ch); lob = np.array(ch["box_min"]); hib = np.array(ch["box_max"]); lob[2] = zf + ZLO; hib[2] = zf + ch["seat_z"] - ZTOP
        shape = np.ceil((hib - lob) / VOX).astype(int); cnt = np.zeros(shape.prod(), np.int32); npass = np.zeros(shape.prod(), np.int16); info = []
        for p in passes:
            P = np.vstack([frame_points(VS, i, lo, hi) for i in p]); T, fit = align(P, ref, refn); P = P @ T[:3, :3].T + T[:3, 3]
            I = np.floor((P - lob) / VOX).astype(int); ok = (I >= 0).all(1) & (I < shape).all(1); f = np.ravel_multi_index(I[ok].T, shape); c_ = np.bincount(f, minlength=len(cnt))
            cnt += c_; npass += c_ >= 2; info.append(dict(frames=len(p), t=round(float(VS["t"][p[0]] - VS["t"][0]), 1), shift_cm=round(100 * float(np.linalg.norm(T[:3, 3])), 2), fit=round(fit, 2)))
        keep = ((cnt >= MINPTS) & (npass >= MINPASS)) | (cnt >= SOLO); keep = keep.reshape(shape)
        legs = [finish_leg(L, M, ch, zf) for L in legs_from_slices(keep, lob, zf, ch)]; allf = sorted(i for p in passes for i in p)
        pick = allf[:: max(len(allf) // 30, 1)]; imgs = vtc.read_frames_exact(VS["video"], [i + views.VSHIFT for i in pick])
        for L in legs:
            col = leg_color(VS, L["line"], pick, imgs); L["col"] = col if col is not None else np.array([0.6, 0.6, 0.6])
            base = tube(L["line"], L["r"], L["col"], ev, ef, ec, base)
            made.append(dict(chair=ch["id"], center=np.round(L["line"].mean(0), 3).tolist(), normal=[1.0, 0.0, 0.0], zspan_cm=round(100 * L["zspan"], 1), radius_cm=round(100 * L["r"], 2), vox=L["n"], smooth=L["smooth"], fit_err_cm=L["fit_err_cm"], to_wheel=L["to_wheel"], color=np.round(L["col"], 3).tolist()))
        print(f"  의자 #{ch['id']}: 회차 {len(passes)}(프레임 {len(allf)}) · 맞춤 이동 가운데값 {np.median([x['shift_cm'] for x in info]) if info else 0:.1f} cm · 남은 칸 {keep.sum()} → 다리 {len(legs)}개 {[round(100 * L['zspan']) for L in legs]} cm (매끈 {sum(L['smooth'] for L in legs)} · 바퀴까지 {sum(L['to_wheel'] for L in legs)}) · {time.time() - t1:.0f}초")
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
