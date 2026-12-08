"""SAM 마스크로 의자 다리를 깎아 세우기: 여러 사진에서 오려낸 다리 윤곽이 모두 겹치는 자리만 남김(시각 외피, visual hull).
python sam_carve.py <작업> <vt 출력(바탕)> <새 출력> --chair=6[,..] [--vox=0.005] [--n=40] [--fig=<폴더>]
사용자: 막대 · 곡선 맞추기 · 깊이 칸 잇기가 모두 "별로" → "SAM 으로 가자". 옛 토막과 새 조각을 함께 걷어내고 다리를 통째로 다시 세움.
 1) 의자마다 좌석 밑 상자(좌석 둘레 + 5 cm, 바닥 위 1 cm ~ 좌석 밑 + 2 cm). 사진 = 그 의자를 한 번에 가장 오래 본 구간에서 방향이 고루 퍼지게 n 장(구간 안에서는 자세가 mm 단위로 맞음).
 2) 사진마다 SAM(GPU): 힌트 = 그 사진의 LiDAR 에서 상자 안의 '양옆이 뚫린 가는 화소'(서로 먼 점 7개) + 아님 = 의자 둘레 바닥 점. 힌트 점 하나씩 따로 오려(작은 마스크부터, 바닥 섞임 15 % · 화면 4 % 아래) 합침.
 3) 상자의 vox 칸마다: 남김 = 마스크 안에 4장 넘게 · 두 방향(45도 칸) 넘게 · 보인 사진의 40 % 넘게, 지움 = LiDAR 가 그 칸 너머를 본 사진(마스크 밖)이 30 % 넘음.
    (처음에는 '보인 사진의 85 % 에서 마스크 안'이었는데, 사진마다 잡히는 다리가 달라 한 장만 빠져도 그 다리가 깎여 0칸이 됐다.)
 4) 남은 칸 → 가우스 흐림 → 마칭 큐브 → 색 = 보인 사진의 화소 가운데값(의자마다 무채색이면 한 색). 상자 안 좌석 밑의 옛 면(바닥 · 좌석 아님)은 지우고 이것으로 바꿈."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "missing")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views, sam_common as SC
from scipy import ndimage as ndi
from skimage.measure import marching_cubes
from depth_legs import chair_frames
from leg_votes import find_chairs, load_mesh
from thin_px import thin_mask
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
want = [int(x) for x in opt("chair", "").split(",") if x]; VOX, NF, fig = float(opt("vox", 0.005)), int(opt("n", 40)), opt("fig", None); t0 = time.time()
M = load_mesh(job, src); zf = M["zf"]; cam = vtc.cameras(job); VS = views.load(job, cam); chairs = [c for c in find_chairs(M) if not want or c["id"] in want]; S = SC.Sam("GPU")
ev, ef, ec, base, made, kill = [], [], [], 0, [], np.zeros(len(M["G"]["Visual"][1]), bool)

for ch in chairs:
    seat = zf + ch["seat_z"]; lo = np.array(ch["box_min"], float) - [0.05, 0.05, 0]; hi = np.array(ch["box_max"], float) + [0.05, 0.05, 0]; lo[2], hi[2] = zf + 0.01, seat + 0.02
    passes = chair_frames(VS, ch, every=1)
    if not passes: continue
    best = sorted(r for p_ in passes for r in p_); ctr = (lo + hi) / 2; az = np.array([np.degrees(np.arctan2(VS["T"][r][1, 3] - ctr[1], VS["T"][r][0, 3] - ctr[0])) % 360 for r in best])      # 모든 구간: 한 구간만 쓰면 한쪽에서만(연구실 회의 의자 35도) 봐서 깎을 수 없었다
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]); cand = []
    for j, r in enumerate(best):                                                                         # 상자 전체가 화면 안 · 0.7 ~ 2.2 m 인 사진만(처음에는 방향만 보고 골라 의자가 멀거나 가장자리에 걸친 사진이 많았다)
        u, v, z = views.project(VS, r, corners); dist = float(np.linalg.norm(ctr - VS["T"][r][:3, 3]))
        uc, vc, zc = views.project(VS, r, ctr[None]); inside = float(((z > 0.3) & (u > 0) & (v > 0) & (u < 1920) & (v < 1440)).mean())
        if zc[0] > 0.3 and 0.15 * 1920 < uc[0] < 0.85 * 1920 and 0.15 * 1440 < vc[0] < 0.85 * 1440 and inside >= 0.6 and 0.7 < dist < 2.2 and os.path.exists(VS["depth"].format(r)): cand.append((j, r, dist))      # 가운데가 화면 안쪽 70 % · 상자 모서리 60 % 넘게 화면 안(모두 안으로 하니 4장뿐이었다)
    bins = {}
    for j, r, d_ in cand: bins.setdefault(int(az[j] // 30), []).append((abs(d_ - 1.3), r))
    per = int(np.ceil(NF / max(len(bins), 1))); pick = []                                              # 찍힌 방향 칸에 장수를 나눠 줌(칸마다 3장으로 묶으니 방향이 몰린 의자는 5장뿐이었다)
    for b_, cb in bins.items():
        got = 0
        for _, r in sorted(cb):
            if all(abs(r - q) > 20 for q in pick): pick.append(r); got += 1
            if got >= per: break
    imgs = vtc.read_frames_exact(VS["video"], [r + views.VSHIFT for r in pick]); masks = {}; spread = np.ptp(az) if len(az) else 0
    for r in pick:
        if r + views.VSHIFT not in imgs: continue
        rgb = imgs[r + views.VSHIFT]; D = vtc.read_depth(VS["depth"].format(r)); cf = cv2.imread(VS["conf"].format(r), cv2.IMREAD_UNCHANGED); Dv = np.where(cf >= 2, D, 0).astype(np.float32); sx = D.shape[1] / 1920
        fx, fy, cx, cy = VS["K"][r] * sx; T = VS["T"][r]; jj, ii = np.nonzero(Dv > 0); zz = Dv[jj, ii]; Q = np.c_[(ii - cx) * zz / fx, (jj - cy) * zz / fy, zz] @ T[:3, :3].T + T[:3, 3]
        floor = np.zeros(D.shape, bool); floor[jj, ii] = Q[:, 2] < zf + 0.02
        tm = thin_mask(Dv, 6); tj, ti = np.nonzero(tm); tz = Dv[tj, ti]; TQ = np.c_[(ti - cx) * tz / fx, (tj - cy) * tz / fy, tz] @ T[:3, :3].T + T[:3, 3]
        inb = ((TQ >= lo + [0, 0, 0.02]) & (TQ <= hi - [0, 0, 0.03])).all(1)
        if inb.sum() < 3: nskip = locals().get('nskip', 0) + 1; continue
        cand = np.c_[ti[inb], tj[inb]] / sx; pos = [cand[0]]
        for _ in range(min(7, len(cand)) - 1): pos.append(cand[int(np.argmax(np.min(np.linalg.norm(cand[:, None] - np.array(pos)[None], axis=2), 1)))])
        ang = np.linspace(0, 2 * np.pi, 10, endpoint=False); rad = 0.5 * np.linalg.norm(hi[:2] - lo[:2]) + 0.15; ring = np.c_[ctr[0] + rad * np.cos(ang), ctr[1] + rad * np.sin(ang), np.full(10, zf + 0.005)]
        nu, nv, nz = views.project(VS, r, ring); neg = np.c_[nu, nv][(nz > 0.2) & (nu > 5) & (nv > 5) & (nu < 1915) & (nv < 1435)][:5]
        E = S.embed(rgb); fl_big = cv2.resize(floor.astype(np.uint8), (1920, 1440), interpolation=cv2.INTER_NEAREST) > 0; union = np.zeros((1440, 1920), bool); nk = 0
        for p_ in pos:                                                                                 # 힌트 점 하나씩 따로 오려 합침(한꺼번에 주면 사진마다 다리 일부만 잡혔다)
            Mk, sc = S.masks(E, np.vstack([p_[None], neg]), np.r_[1, np.zeros(len(neg))])
            for kk in np.argsort(Mk.reshape(3, -1).sum(1)):                                            # 작은 것부터: 바닥 섞임 15 % 아래 · 화면의 4 % 아래인 첫 마스크
                fr_ = float((Mk[kk] & fl_big).sum()) / max(Mk[kk].sum(), 1)
                if fr_ < 0.15 and Mk[kk].mean() < 0.04 and Mk[kk][int(p_[1]), int(p_[0])]: union |= Mk[kk]; nk += 1; break
        if nk == 0: continue
        k, cov, bad, sc = 0, [float(np.mean([union[int(q[1]), int(q[0])] for q in pos]))], [float((union & fl_big).sum()) / max(union.sum(), 1)], [nk / len(pos)]; Mk = union[None]
        mk_ = cv2.dilate(Mk[k].astype(np.uint8), np.ones((9, 9), np.uint8)) > 0                     # 구간 사이 자세 어긋남(1 ~ 2 cm)을 견디게 마스크를 4 화소 넓힘
        masks[r] = (mk_, D, cf); print(f"    줄 {r}: 힌트 {len(pos)}+{len(neg)} · 마스크 {k + 1} (힌트 덮음 {cov[k]:.2f}, 바닥 섞임 {bad[k]:.2f}, 점수 {sc[k]:.2f})", flush=True)
    # 3) 깎기
    shp = np.ceil((hi - lo) / VOX).astype(int); I = np.indices(shp).reshape(3, -1).T; P = lo + (I + 0.5) * VOX; seen = np.zeros(len(P), np.int16); inm = np.zeros(len(P), np.int16); free = np.zeros(len(P), np.int16); azb = np.zeros((len(P), 8), bool)
    for r, (mk, D, cf) in masks.items():
        u, v, z = views.project(VS, r, P); ok = (z > 0.2) & (u >= 0) & (v >= 0) & (u < 1919) & (v < 1439); sx = D.shape[1] / 1920; i = np.flatnonzero(ok)
        d = D[np.clip((v[i] * sx).astype(int), 0, D.shape[0] - 1), np.clip((u[i] * sx).astype(int), 0, D.shape[1] - 1)]; vis = (d <= 0) | (z[i] < d + 0.05); i = i[vis]
        d = d[vis]; seen[i] += 1; hitm = mk[v[i].astype(int), u[i].astype(int)]; inm[i[hitm]] += 1; free[i[(~hitm) & (d > 0) & (d > z[i] + np.maximum(0.04, 0.03 * z[i]))]] += 1
        o = VS["T"][r][:3, 3]; b = (np.degrees(np.arctan2(o[1] - P[i[hitm], 1], o[0] - P[i[hitm], 0])) % 360 // 45).astype(int); azb[i[hitm], b] = True
    keep = (inm >= 4) & (azb.sum(1) >= 2) & (inm >= 0.4 * seen) & (free < 0.3 * np.maximum(seen, 1)); g = keep.reshape(shp)      # 남김 = 마스크 안 4장 · 두 방향 넘음, 지움 = LiDAR 가 그 너머를 본 사진이 30 % 넘음(마스크가 빠진 사진은 지우는 근거로 안 씀)
    rt = inm / np.maximum(seen, 1); print(f"    (마스크 안 4장 넘는 칸 {(inm >= 4).sum()} · 그중 빈 공간으로 지운 칸 {((inm >= 4) & (free >= 0.3 * np.maximum(seen, 1))).sum()})", flush=True); print(f"    (보인 사진 수 최대 {seen.max()} · 가운데 {np.median(seen[seen > 0]) if (seen > 0).any() else 0:.0f} · 10장 넘게 본 칸 {(seen >= 10).sum()} · 그중 마스크 비율 0.5 / 0.7 / 0.85 넘는 칸 {[(rt[seen >= 10] >= q).sum() for q in (0.5, 0.7, 0.85)]} · 방향 둘 넘음 {(azb.sum(1) >= 2).sum()})", flush=True)
    spread = float(len(set((np.round(az / 45) % 8).astype(int).tolist())) * 45)
    lab, n = ndi.label(g, structure=np.ones((3, 3, 3))); sz = ndi.sum(g, lab, range(1, n + 1)); g = np.isin(lab, 1 + np.flatnonzero(sz >= 40))
    print(f"  의자 #{ch['id']}: 사진 {len(masks)}장(고른 {len(pick)} · 힌트 모자라 뺀 {locals().get('nskip', 0)} · 후보 {len(cand)} · 방향 {spread:.0f}도) · 남은 칸 {int(g.sum())} / {g.size} ({time.time() - t0:.0f}초)", flush=True)
    if fig:
        os.makedirs(fig, exist_ok=True); rr = list(masks)[:: max(len(masks) // 4, 1)][:4]; tiles = []
        for r in rr:
            mk = masks[r][0]; im = imgs[r + views.VSHIFT].copy(); im[mk] = (0.5 * im[mk] + 0.5 * np.array([255, 0, 255])).astype(np.uint8); ys, xs = np.nonzero(mk)
            if len(ys): tiles.append(cv2.resize(im[max(ys.min() - 80, 0):ys.max() + 80, max(xs.min() - 80, 0):xs.max() + 80], (480, 360)))
        if tiles: cv2.imwrite(os.path.join(fig, f"chair{ch['id']}_masks.jpg"), cv2.cvtColor(np.hstack(tiles), cv2.COLOR_RGB2BGR))
    if g.sum() < 50: continue
    gg = ndi.gaussian_filter(np.pad(g.astype(np.float32), 2), 0.8); vtx, fac, _, _ = marching_cubes(gg, 0.45); Pm = lo + (vtx - 2 + 0.5) * VOX; fac = fac[:, ::-1].copy()
    cols = []
    for r, (mk, D, cf) in list(masks.items())[::2]:                                                  # 색: 보인 사진의 화소(마스크 안인 것만)
        u, v, z = views.project(VS, r, Pm); ok = (z > 0.2) & (u >= 0) & (v >= 0) & (u < 1919) & (v < 1439); ok[ok] &= mk[v[ok].astype(int), u[ok].astype(int)]
        cols.append(imgs[r + views.VSHIFT][v[ok].astype(int), u[ok].astype(int)])
    cc = np.vstack(cols).astype(float) if cols else np.zeros((0, 3)); lum = cc.mean(1) if len(cc) else cc; grey = cc[((cc.max(1) - cc.min(1)) < 18) & (lum > 50) & (lum < 210)] if len(cc) else cc
    col = (np.median(grey if len(grey) > 50 else cc, 0) / 255.0) if len(cc) else np.array([0.5, 0.5, 0.5])
    ev.append(Pm); ef.append(fac + base); ec.append(np.tile(col, (len(Pm), 1))); base += len(Pm)
    V = M["G"]["Visual"][0]; F = M["G"]["Visual"][1]; c3 = V[F].mean(1); inbox = ((c3 >= lo + [0.03, 0.03, 0.015]) & (c3 <= hi - [0.03, 0.03, 0.04])).all(1); kill |= inbox      # 좌석 밑 옛 면(바닥 · 좌석 · 상자 가장자리는 남김)
    made.append(dict(chair=ch["id"], center=np.round(ctr, 3).tolist(), normal=[1.0, 0.0, 0.0], frames=len(masks), voxels=int(g.sum()), faces=int(len(fac)), color=np.round(col, 3).tolist(), old_faces_removed=int(inbox.sum())))
    if fig:
        os.makedirs(fig, exist_ok=True); rr = list(masks)[:: max(len(masks) // 4, 1)][:4]; tiles = []
        for r in rr:
            mk = masks[r][0]; im = imgs[r + views.VSHIFT].copy(); im[mk] = (0.5 * im[mk] + 0.5 * np.array([255, 0, 255])).astype(np.uint8); ys, xs = np.nonzero(mk)
            if len(ys): tiles.append(cv2.resize(im[max(ys.min() - 80, 0):ys.max() + 80, max(xs.min() - 80, 0):xs.max() + 80], (480, 360)))
        if tiles: cv2.imwrite(os.path.join(fig, f"chair{ch['id']}_masks.jpg"), cv2.cvtColor(np.hstack(tiles), cv2.COLOR_RGB2BGR))
print(f"의자 {len(made)}개 · {time.time() - t0:.0f}초")
if "--dry" in sys.argv: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev: np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32))
np.save(os.path.join(out, "visual_drop.npy"), np.load(os.path.join(src, "visual_drop.npy")) | kill); res["sam_carve"] = made; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
