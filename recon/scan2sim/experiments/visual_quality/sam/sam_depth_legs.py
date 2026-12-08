"""SAM 이 다리라고 오려낸 화소 + 그 사진의 깊이 = 다리 3D 점 → 한 구간 안에서만 모아 다리 세우기.
python sam_depth_legs.py <작업> <vt 출력(바탕)> <새 출력> --chair=6[,..] [--n=24] [--vox=0.01] [--fig=<폴더>]
앞 판(sam_carve.py, 여러 사진 마스크를 겹쳐 깎기)은 실패: 한 구간은 한쪽(35도)에서만 봐서 깊이 방향을 못 깎고, 구간을 섞으면 자세 어긋남(수 cm)에 2 cm 다리가 깎여 나갔다.
여기서는 겹쳐 깎지 않는다:
 1) 의자마다 그 의자를 한 번에 가장 오래 본 구간에서 n 장(구간 안은 자세가 mm 단위로 맞음).
 2) 사진마다 SAM(힌트 점 하나씩 따로 오려 합침 — sam_carve 와 같음) → 다리 마스크.
 3) 마스크 안 화소에 깊이를 붙임: 모델 깊이(그 의자 둘레 LiDAR 에 맞춘 것, 700×518 — 가는 다리가 살아 있음)를 마스크 안에서만, 마스크를 3 화소 안쪽으로 줄여 가장자리(배경 깊이가 섞임)는 뺌.
    좌석 밑 상자 안 3D 점만. 1 cm 칸에 사진 수를 세어 3장 넘게 겹친 칸만(한두 장의 잘못된 깊이는 빠짐).
 4) 남은 칸 → 가우스 흐림 → 마칭 큐브 → 색 = 마스크 안 화소의 무채색 가운데값. 옛 면은 새 칸에서 3 cm 안인 것만 지움(새 다리가 실제로 생긴 자리만 바꿈)."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "missing")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learned_depth")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views, sam_common as SC, ld_common as L
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
from skimage.measure import marching_cubes
from depth_legs import chair_frames
from leg_votes import find_chairs, load_mesh
from thin_px import thin_mask
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
want = [int(x) for x in opt("chair", "").split(",") if x]; NF, VOX, fig = int(opt("n", 24)), float(opt("vox", 0.01)), opt("fig", None); t0 = time.time()
M = load_mesh(job, src); zf = M["zf"]; cam = vtc.cameras(job); VS = views.load(job, cam); chairs = [c for c in find_chairs(M) if not want or c["id"] in want]
S = SC.Sam("GPU"); DM = L.compile_models(("NPU",))[0][1]; ev, ef, ec, base, made, kill = [], [], [], 0, [], np.zeros(len(M["G"]["Visual"][1]), bool)


def back(D, K, T):
    h, w = D.shape; fx, fy, cx, cy = K; jj, ii = np.mgrid[0:h, 0:w]
    return (np.stack([(ii - cx) * D / fx, (jj - cy) * D / fy, D], -1).reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]).reshape(h, w, 3)


for ch in chairs:
    seat = zf + ch["seat_z"]; lo = np.array(ch["box_min"], float) - [0.05, 0.05, 0]; hi = np.array(ch["box_max"], float) + [0.05, 0.05, 0]; lo[2], hi[2] = zf + 0.01, seat + 0.02; ctr = (lo + hi) / 2
    passes = chair_frames(VS, ch, every=1)
    if not passes: continue
    best = max(passes, key=len); pick = [r for r in best[:: max(len(best) // NF, 1)] if os.path.exists(VS["depth"].format(r))][:NF]
    imgs = vtc.read_frames_exact(VS["video"], [r + views.VSHIFT for r in pick]); cnt = {}; colors = []; used = 0; ex = []
    for r in pick:
        if r + views.VSHIFT not in imgs: continue
        rgb = imgs[r + views.VSHIFT]; D = vtc.read_depth(VS["depth"].format(r)); cf = cv2.imread(VS["conf"].format(r), cv2.IMREAD_UNCHANGED); Dv = np.where(cf >= 2, D, 0).astype(np.float32); T = VS["T"][r]
        sx = D.shape[1] / 1920; Kl = VS["K"][r] * sx; Pl = back(Dv, Kl, T); floor = (Dv > 0) & (Pl[..., 2] < zf + 0.02)
        tm = thin_mask(Dv, 6); inb = tm & ((Pl >= lo + [0, 0, 0.02]) & (Pl <= hi - [0, 0, 0.03])).all(-1); tj, ti = np.nonzero(inb)
        if len(tj) < 3: continue
        cand = np.c_[ti, tj] / sx; pos = [cand[0]]
        for _ in range(min(7, len(cand)) - 1): pos.append(cand[int(np.argmax(np.min(np.linalg.norm(cand[:, None] - np.array(pos)[None], axis=2), 1)))])
        ang = np.linspace(0, 2 * np.pi, 10, endpoint=False); rad = 0.5 * np.linalg.norm(hi[:2] - lo[:2]) + 0.15; ring = np.c_[ctr[0] + rad * np.cos(ang), ctr[1] + rad * np.sin(ang), np.full(10, zf + 0.005)]
        nu, nv, nz = views.project(VS, r, ring); neg = np.c_[nu, nv][(nz > 0.2) & (nu > 5) & (nv > 5) & (nu < 1915) & (nv < 1435)][:5]
        E = S.embed(rgb); fl_big = cv2.resize(floor.astype(np.uint8), (1920, 1440), interpolation=cv2.INTER_NEAREST) > 0; mk = np.zeros((1440, 1920), bool)
        for p_ in pos:
            Mk, sc = S.masks(E, np.vstack([p_[None], neg]), np.r_[1, np.zeros(len(neg))])
            for kk in np.argsort(Mk.reshape(3, -1).sum(1)):
                if float((Mk[kk] & fl_big).sum()) / max(Mk[kk].sum(), 1) < 0.15 and Mk[kk].mean() < 0.04 and Mk[kk][int(p_[1]), int(p_[0])]: mk |= Mk[kk]; break
        if not mk.any(): continue
        # 깊이: 모델 깊이를 의자 둘레 LiDAR 로 맞춤
        near = ((Pl >= lo - 0.3) & (Pl <= hi + 0.3)).all(-1) & (Dv > 0)
        if near.sum() < 200: continue
        Dm, (_, _, npx, rel) = L.align(DM(L.prep(rgb))[0].squeeze(), np.where(near, Dv, 0).astype(np.float32))
        if not np.isfinite(rel) or rel > 0.05: continue
        mm = cv2.resize(cv2.erode(mk.astype(np.uint8), np.ones((7, 7), np.uint8)), (L.W, L.H), interpolation=cv2.INTER_NEAREST) > 0      # 가장자리 3 화소 뺌(배경 깊이 섞임)
        Km = VS["K"][r] * (L.W / 1920.0); Pm = back(np.where(mm, Dm, 0).astype(np.float32), Km, T)[mm & (Dm > 0)]
        Pm = Pm[((Pm >= lo) & (Pm <= hi)).all(1)]
        if len(Pm) < 20: continue
        for key in set(map(tuple, np.floor(Pm / VOX).astype(int))): cnt[key] = cnt.get(key, 0) + 1
        small = cv2.resize(rgb, (L.W, L.H), interpolation=cv2.INTER_AREA); colors.append(small[mm][::7]); used += 1
        if fig and len(ex) < 4: o = rgb.copy(); o[mk] = (0.5 * o[mk] + 0.5 * np.array([255, 0, 255])).astype(np.uint8); ex.append(o)
    K_ = np.array([k for k, n in cnt.items() if n >= 3], int).reshape(-1, 3)
    print(f"  의자 #{ch['id']}: 구간 {len(best)}장 중 {used}장 · 3장 넘게 겹친 1 cm 칸 {len(K_)} (전체 칸 {len(cnt)}) ({time.time() - t0:.0f}초)", flush=True)
    if fig and ex:
        os.makedirs(fig, exist_ok=True); cv2.imwrite(os.path.join(fig, f"chair{ch['id']}_sd_masks.jpg"), cv2.cvtColor(np.hstack([cv2.resize(e_, (640, 480)) for e_ in ex]), cv2.COLOR_RGB2BGR))
    if len(K_) < 20: continue
    lo_ = K_.min(0) - 3; g = np.zeros(K_.max(0) - lo_ + 4, np.float32); g[tuple((K_ - lo_).T)] = 1.0; lab, n = ndi.label(g > 0, structure=np.ones((3, 3, 3))); sz = ndi.sum(g > 0, lab, range(1, n + 1)); g[np.isin(lab, 1 + np.flatnonzero(sz < 10))] = 0
    g = ndi.gaussian_filter(g, 0.6); vtx, fac, _, _ = marching_cubes(g, 0.4); Pm = (vtx + lo_ + 0.5) * VOX; fac = fac[:, ::-1].copy()
    cc = np.vstack(colors).astype(float); lum = cc.mean(1); grey = cc[((cc.max(1) - cc.min(1)) < 18) & (lum > 50) & (lum < 210)]; col = np.median(grey if len(grey) > 50 else cc, 0) / 255.0
    ev.append(Pm); ef.append(fac + base); ec.append(np.tile(col, (len(Pm), 1))); base += len(Pm)
    V, F = M["G"]["Visual"][0], M["G"]["Visual"][1]; c3 = V[F].mean(1); near_new = cKDTree((K_ + 0.5) * VOX).query(c3, distance_upper_bound=0.03)[0] < 0.03; inbox = ((c3 >= lo) & (c3 <= hi)).all(1) & (c3[:, 2] > zf + 0.015) & (c3[:, 2] < seat - 0.02)
    kill |= near_new & inbox; made.append(dict(chair=ch["id"], center=np.round(ctr, 3).tolist(), normal=[1.0, 0.0, 0.0], frames=used, voxels=int(len(K_)), faces=int(len(fac)), color=np.round(col, 3).tolist(), old_faces_removed=int((near_new & inbox).sum())))
print(f"의자 {len(made)}개 · {time.time() - t0:.0f}초")
if "--dry" in sys.argv: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev: np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32))
np.save(os.path.join(out, "visual_drop.npy"), np.load(os.path.join(src, "visual_drop.npy")) | kill); res["sam_depth_legs"] = made; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
