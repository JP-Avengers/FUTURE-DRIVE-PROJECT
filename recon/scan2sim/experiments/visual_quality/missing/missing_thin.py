"""사진(LiDAR)에는 보이는데 지금 메쉬에는 빠진 곳 찾기 — 물건 종류 · 방 좌표 없이(사용자: "다른 비슷한 방에서도 의자 다리 같은 것에만 적용하려면").
python missing_thin.py <작업> <vt 출력(지금 메쉬)> <결과 폴더> [--every=3] [--vox=0.02] [--thin=1] [--model=1] [--rebuild=<새 vt 출력>]
의자 · 책상 다리처럼 가는 것은 사진 한 장의 LiDAR 깊이에는 찍혀 있는데, 12분을 합치는 단계에서 녹아 메쉬에서 빠진다(learned_depth/RESULT.md · vision_depth).
 1) 증거: 키프레임마다 지금 메쉬를 그 자세에서 그려 깊이를 구하고, LiDAR(신뢰도 2) 또는 모델 깊이(그 사진의 LiDAR 에 맞춘 것, --model)가 메쉬보다 max(5 cm, 3 %) 넘게 앞에 무언가를 본 화소 = "메쉬에 없는 것"을 3D 로 올려 2 cm 칸에 셈.
    --thin: 그 화소의 양옆(가로나 세로 양쪽 6 화소 안)이 15 cm 넘게 먼 것만 = 가는 것만. 처음 판(--thin=0)은 책상 모서리 · 책장 앞면처럼 자세 어긋남으로 밀린 면 가장자리를 많이 잡았다.
 2) 확인: 증거가 3장 넘게 쌓인 칸만, 모든 키프레임에 다시 비춰 — 그 칸이 메쉬 면보다 앞이라 보였어야 하는 사진에서 LiDAR 가 그 깊이를 봤나(맞음) / 그 너머를 봤나(비었음).
    남기는 칸 = 맞음 4장 넘고 맞음 비율 0.5 넘고 두 방향(45도 칸) 넘게에서 본 것. 움직인 사람 · 한두 장의 튀는 깊이 · 유리 너머는 여기서 걸러짐.
 3) 남은 칸을 이어진 덩어리 = "빠진 곳" 하나로 묶어 zones.json(자리 · 크기 · 높이 · 칸 수)과 그림(위에서 본 지도 · 실제 사진 위 표시)으로.
바닥 위 2 cm 아래는 뺌(바닥 자체).
 4) --rebuild: 찾은 자리(2 cm 칸 + 둘레 한 칸)에서만 1 cm 칸으로 같은 확인(맞음 3장 · 비율 0.5 · 두 방향)을 다시 해 남은 칸을 부드럽게 이어(가우스 흐림 → 마칭 큐브) 면으로 만들고,
    색은 그 면이 보인 키프레임 사진(앞이 안 막힌 것)의 가운데값. 바탕 출력을 복사해 extra_NNN.npz 로 덧붙임 — 다른 곳 · 있던 메쉬는 건드리지 않는다."""
import sys, os, json, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes"))
import numpy as np, cv2, vtc, cmpv, views
from scipy import ndimage as ndi
from PIL import Image, ImageDraw, ImageFont
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, dst = a[:3]; opt = lambda k, d: float(next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d))
EVERY, VOX, THIN, MODEL = int(opt("every", 3)), opt("vox", 0.02), int(opt("thin", 1)), int(opt("model", 1)); os.makedirs(dst, exist_ok=True); t0 = time.time(); name = os.path.basename(os.path.normpath(dst))
G, _, sc = cmpv.scenes(job, src); cam = vtc.cameras(job); VS = views.load(job, cam); rows = np.asarray(cam["row"]).astype(int); K = cam["K"]; w, h = int(K[0]), int(K[1])
res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); fl = [s for s in res["sheets"] if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]
zf = float(fl[0]["d"]) if fl else float(np.percentile(G["Visual"][0][:, 2], 1))
ks = [k for k in range(0, len(rows), EVERY) if os.path.exists(VS["depth"].format(rows[k]))]; F_ = {}


def lidar(k):
    r = rows[k]; D = vtc.read_depth(VS["depth"].format(r)); cf = cv2.imread(VS["conf"].format(r), cv2.IMREAD_UNCHANGED)
    if D.shape != (h, w): D = cv2.resize(D, (w, h), interpolation=cv2.INTER_NEAREST); cf = cv2.resize(cf, (w, h), interpolation=cv2.INTER_NEAREST) if cf is not None else None
    return np.where((cf >= 2) if cf is not None else True, D, 0).astype(np.float32)


def thin_mask(D, R):
    """양옆이 뚫린 화소: 가로(왼 · 오) 또는 세로(위 · 아래) 양쪽 모두 R 화소 안에 15 cm 넘게 먼 화소가 있음. 책상 모서리 · 면 가장자리(한쪽만 뚫림)는 빠짐."""
    big = np.where(D > 0, D, 99.0).astype(np.float32); out = np.zeros(D.shape, bool)
    for ax in (0, 1):
        k = np.ones((1, R) if ax == 1 else (R, 1), np.uint8); far = big + 0.15
        a_ = np.zeros(D.shape, bool); b_ = np.zeros(D.shape, bool)
        for s_ in range(1, R + 1):
            sh = np.roll(big, s_, axis=ax); a_ |= sh > far
            sh = np.roll(big, -s_, axis=ax); b_ |= sh > far
        out |= a_ & b_
    return out & (D > 0)


PRED = {}
def model_all(ks):
    """모델 깊이를 미리 한꺼번에: 영상 꺼내기(스레드, 40장씩) → NPU · GPU 비동기 큐(2 : 1) — 겹쳐 돌려 한 장씩 할 때(연구실 7분 47초)보다 훨씬 빠르게."""
    import threading, queue, openvino as ov
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learned_depth")); import ld_common as L
    models = L.compile_models(("NPU", "GPU")); fq = queue.Queue(maxsize=64)
    def dec():
        for i in range(0, len(ks), 40):
            part = ks[i:i + 40]; fr = vtc.read_frames_exact(VS["video"], [rows[k] + views.VSHIFT for k in part])
            for k in part:
                if rows[k] + views.VSHIFT in fr: fq.put((k, fr[rows[k] + views.VSHIFT]))
        fq.put(None)
    qs = []
    for d, cm in models:
        q = ov.AsyncInferQueue(cm); q.set_callback(lambda req, k: PRED.__setitem__(k, req.get_output_tensor(0).data.squeeze().copy())); qs.append(q)
    th = threading.Thread(target=dec, daemon=True); th.start(); n = 0
    while True:
        it = fq.get()
        if it is None: break
        k, rgb = it; (qs[0] if len(qs) == 1 or n % 3 != 2 else qs[1]).start_async({0: L.prep(rgb)}, k); n += 1
    for q in qs: q.wait_all()
    return L


def model_depth(k, lidD, L):
    """미리 만든 모델 깊이를 그 사진의 LiDAR 에 맞춰 키프레임 깊이 크기로 줄인 것(가는 것을 지우지 않게 2×2 안 가장 가까운 값)."""
    if k not in PRED: return None, None
    Dm, (_, _, n, rel) = L.align(PRED[k], lidD)
    if not np.isfinite(rel) or rel > 0.06: return None, None
    big = cv2.resize(np.where(Dm > 0, Dm, 99.0), (w * 2, h * 2), interpolation=cv2.INTER_AREA)
    return cv2.erode(big, np.ones((2, 2), np.uint8))[::2, ::2], rel


# 1) 증거
LM = model_all(ks) if MODEL else None
if MODEL: print(f"[{name}] 모델 깊이 {len(PRED)}장 ({time.time() - t0:.0f}초)", flush=True)
fx, fy, cx, cy = K[2:]; uu, vv = np.meshgrid(np.arange(w), np.arange(h)); hits = {}
for k in ks:
    T = cam["T"][k]; _, hit, zm = sc.view(T, K); zm = np.where(hit, zm, np.inf); D = lidar(k); F_[k] = (zm, D); srcs = [D]
    if MODEL:
        Dm, _ = model_depth(k, D, LM)
        if Dm is not None: srcs.append(Dm); F_[k] = (zm, D, Dm)
    P = []
    for Dx in srcs:
        ev = (Dx > 0.2) & (Dx < 4.0) & (Dx < zm - np.maximum(0.05, 0.03 * Dx))
        if THIN: ev &= thin_mask(Dx, 6)
        if ev.any(): z = Dx[ev]; P.append(np.c_[(uu[ev] - cx) * z / fx, (vv[ev] - cy) * z / fy, z] @ T[:3, :3].T + T[:3, 3])
    if not P: continue
    P = np.vstack(P); P = P[P[:, 2] > zf + 0.02]
    for key in set(map(tuple, np.floor(P / VOX).astype(int))): hits[key] = hits.get(key, 0) + 1
cand = np.array([k_ for k_, n in hits.items() if n >= 3], int).reshape(-1, 3); print(f"[{name}] ① 키프레임 {len(ks)}장 · 증거 칸 {len(hits)} → 3장 넘게 {len(cand)} ({time.time() - t0:.0f}초)", flush=True)

# 2) 확인
C = (cand + 0.5) * VOX; agree = np.zeros(len(C), int); free = np.zeros(len(C), int); az = np.zeros((len(C), 8), bool)
for k in ks:
    T = cam["T"][k]; zm, D = F_[k][:2]; Dm = F_[k][2] if len(F_[k]) > 2 else None; X = (C - T[:3, 3]) @ T[:3, :3]; z = X[:, 2]; ok = z > 0.2; u = np.full(len(C), -1); v = np.full(len(C), -1)
    u[ok] = np.round(fx * X[ok, 0] / z[ok] + cx).astype(int); v[ok] = np.round(fy * X[ok, 1] / z[ok] + cy).astype(int); ok &= (u >= 0) & (v >= 0) & (u < w) & (v < h)
    i = np.flatnonzero(ok); d = D[v[i], u[i]]; m = zm[v[i], u[i]]; vis = (z[i] < m + 0.02) & (d > 0); tol = np.maximum(0.03, 0.02 * z[i])
    ag = vis & (np.abs(d - z[i]) < tol); fr = vis & (d > z[i] + np.maximum(0.05, 0.03 * z[i]))
    if Dm is not None:                                                                                  # 모델 깊이: 맞음은 더하고, 비었음은 LiDAR 와 둘 다 너머를 볼 때만
        dm = Dm[v[i], u[i]]; vis2 = (z[i] < m + 0.02); ag |= vis2 & (np.abs(dm - z[i]) < np.maximum(0.04, 0.03 * z[i])); fr &= ~(np.abs(dm - z[i]) < np.maximum(0.04, 0.03 * z[i]))
    agree[i[ag]] += 1; free[i[fr]] += 1
    b = (np.degrees(np.arctan2(T[1, 3] - C[i[ag], 1], T[0, 3] - C[i[ag], 0])) % 360 // 45).astype(int); az[i[ag], b] = True
ratio = agree / np.maximum(agree + free, 1); keep = (agree >= 4) & (ratio >= 0.5) & (az.sum(1) >= 2); kc = cand[keep]
print(f"[{name}] ② 확인: 남은 칸 {len(kc)} (맞음 비율 가운데 {np.median(ratio[keep]) if keep.any() else 0:.2f}) ({time.time() - t0:.0f}초)", flush=True)

# 3) 덩어리
zones = []
if len(kc):
    lo = kc.min(0); g = np.zeros(kc.max(0) - lo + 1, bool); g[tuple((kc - lo).T)] = True; lab, n = ndi.label(g, structure=np.ones((3, 3, 3)))
    for q in range(1, n + 1):
        I = np.argwhere(lab == q) + lo
        if len(I) < 5: continue
        P = (I + 0.5) * VOX; ext = P.max(0) - P.min(0) + VOX
        zones.append(dict(id=len(zones), voxels=int(len(I)), center=np.round(P.mean(0), 3).tolist(), size_m=np.round(ext, 2).tolist(), z_from_floor=[round(float(P[:, 2].min() - zf), 2), round(float(P[:, 2].max() - zf), 2)],
                          thin=bool(sorted(ext)[1] <= 0.12), pts=P.round(3).tolist()))
zones.sort(key=lambda z_: -z_["voxels"]); allp = np.array([p for z_ in zones for p in z_["pts"]]) if zones else np.zeros((0, 3))
json.dump(dict(job=job, src=src, keyframes=len(ks), voxel=VOX, kept=int(len(allp)), zones=[{k_: v_ for k_, v_ in z_.items() if k_ != "pts"} for z_ in zones], seconds=round(time.time() - t0, 1)), open(os.path.join(dst, "zones.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
np.save(os.path.join(dst, "missing_pts.npy"), allp)
print(f"[{name}] ③ 빠진 곳 {len(zones)}개 (가는 것 {sum(z_['thin'] for z_ in zones)}) · 칸 {len(allp)} · 높이 분포(바닥 위 m) {np.round(np.percentile(allp[:, 2] - zf, [10, 50, 90]), 2).tolist() if len(allp) else []} ({time.time() - t0:.0f}초)", flush=True)

# 그림: 위에서 본 지도 + 실제 사진 위 표시(빠진 칸을 가장 많이 본 키프레임 6장, 서로 떨어진 것)
FN = ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", 20)
V = G["Visual"][0]; s = 120; x0, y0 = V[:, 0].min(), V[:, 1].min(); Wp, Hp = int((V[:, 0].max() - x0) * s) + 1, int((V[:, 1].max() - y0) * s) + 1; plan = np.full((Hp, Wp, 3), 255, np.uint8)
vv_ = V[::7]; plan[((vv_[:, 1] - y0) * s).astype(int), ((vv_[:, 0] - x0) * s).astype(int)] = (200, 200, 200)
if len(allp):
    col = cv2.applyColorMap(np.clip((allp[:, 2] - zf) / 1.5 * 255, 0, 255).astype(np.uint8)[:, None], cv2.COLORMAP_TURBO)[:, 0, ::-1]
    for p, c in zip(allp, col): cv2.circle(plan, (int((p[0] - x0) * s), int((p[1] - y0) * s)), 2, tuple(int(x) for x in c), -1)
pl = Image.fromarray(plan[::-1]); hd = Image.new("RGB", (pl.width, 40), (20, 20, 20)); ImageDraw.Draw(hd).text((8, 8), f"{name}: 메쉬에 빠진 곳(위에서 봄) · 색 = 높이(파랑 바닥 ~ 빨강 1.5 m) · 회색 = 지금 메쉬", font=FN, fill=(255, 255, 255))
cv = Image.new("RGB", (pl.width, pl.height + 40)); cv.paste(hd, (0, 0)); cv.paste(pl, (0, 40)); cv.save(os.path.join(dst, "plan.png"))
if len(allp):
    score = []
    for k in ks:
        T = cam["T"][k]; X = (allp - T[:3, 3]) @ T[:3, :3]; z = X[:, 2]; ok = z > 0.3; u = fx * X[ok, 0] / z[ok] + cx; v = fy * X[ok, 1] / z[ok] + cy; score.append((int(((u > 0) & (v > 0) & (u < w) & (v < h)).sum()), k))
    pick = []
    for n_, k in sorted(score, reverse=True):
        if all(abs(k - p) > 60 for p in pick): pick.append(k)
        if len(pick) == 6: break
    tiles = []
    for k in pick:
        im = cv2.cvtColor(cv2.imread(cam["color"][k]), cv2.COLOR_BGR2RGB); H_, W_ = im.shape[:2]; sx = W_ / w; o = im.copy(); T = cam["T"][k]; X = (allp - T[:3, 3]) @ T[:3, :3]; z = X[:, 2]; ok = z > 0.3
        zm = F_[k][0]
        for p_u, p_v, p_z in zip(fx * X[ok, 0] / z[ok] + cx, fy * X[ok, 1] / z[ok] + cy, z[ok]):
            if 0 <= p_u < w and 0 <= p_v < h and p_z < zm[int(p_v), int(p_u)] + 0.05: cv2.circle(o, (int(p_u * sx), int(p_v * sx)), max(2, int(2 * sx)), (255, 0, 255), -1)
        t_ = np.hstack([im, np.full((H_, 4, 3), 255, np.uint8), o]); t_ = cv2.resize(t_, None, fx=380 / H_, fy=380 / H_); p = Image.fromarray(t_); ImageDraw.Draw(p).text((6, 4), f"키프레임 {k}", font=FN, fill=(255, 255, 0)); tiles.append(np.asarray(p))
    Wt = max(t_.shape[1] for t_ in tiles); tiles = [np.hstack([t_, np.full((t_.shape[0], Wt - t_.shape[1], 3), 255, np.uint8)]) for t_ in tiles]; hd = Image.new("RGB", (Wt, 40), (20, 20, 20))
    ImageDraw.Draw(hd).text((8, 8), f"{name}: 왼쪽 = 실제 사진, 오른쪽 = 분홍: '사진에는 있는데 메쉬에 빠진 곳'으로 잡힌 자리", font=FN, fill=(255, 255, 255)); Image.fromarray(np.vstack([np.asarray(hd)] + tiles)).save(os.path.join(dst, "photos.jpg"), quality=88)
REB = next((x[10:] for x in sys.argv if x.startswith("--rebuild=")), None)
if REB and len(kc):
    import shutil, glob as _g
    from skimage.measure import marching_cubes
    FV = 0.01; reg = set(map(tuple, kc))
    for d_ in np.argwhere(np.ones((3, 3, 3))) - 1: reg |= set(map(tuple, kc + d_))
    reg = np.array(sorted(reg)); off = np.argwhere(np.ones((2, 2, 2))); fine = (reg[:, None, :] * 2 + off[None]).reshape(-1, 3); Cf = (fine + 0.5) * FV; Cf = Cf[Cf[:, 2] > zf + 0.015]; fine = np.floor(Cf / FV).astype(int)
    ag_ = np.zeros(len(Cf), int); fr_ = np.zeros(len(Cf), int); az_ = np.zeros((len(Cf), 8), bool)
    for k in ks:
        T = cam["T"][k]; zm, D = F_[k][:2]; Dm = F_[k][2] if len(F_[k]) > 2 else None; X = (Cf - T[:3, 3]) @ T[:3, :3]; z = X[:, 2]; ok = z > 0.2; u = np.full(len(Cf), -1); v = np.full(len(Cf), -1)
        u[ok] = np.round(fx * X[ok, 0] / z[ok] + cx).astype(int); v[ok] = np.round(fy * X[ok, 1] / z[ok] + cy).astype(int); ok &= (u >= 0) & (v >= 0) & (u < w) & (v < h); i = np.flatnonzero(ok)
        if not len(i): continue
        m = zm[v[i], u[i]]; vis = z[i] < m + 0.02; tol = np.maximum(0.02, 0.015 * z[i]); d = D[v[i], u[i]]
        ag = vis & (d > 0) & (np.abs(d - z[i]) < tol); fr = vis & (d > 0) & (d > z[i] + np.maximum(0.04, 0.025 * z[i]))
        if Dm is not None: dm = Dm[v[i], u[i]]; hitm = vis & (np.abs(dm - z[i]) < np.maximum(0.03, 0.02 * z[i])); ag |= hitm; fr &= ~hitm
        ag &= z[i] < m - np.maximum(0.03, 0.02 * z[i])                                                  # 맞음은 메쉬 면보다 앞에서만 — 처음에 이것이 없어 있던 면에 붙은 칸까지 남아 절반(67,848칸)이 남았다
        ag_[i[ag]] += 1; fr_[i[fr]] += 1; b = (np.degrees(np.arctan2(T[1, 3] - Cf[i[ag], 1], T[0, 3] - Cf[i[ag], 0])) % 360 // 45).astype(int); az_[i[ag], b] = True
    kf_ = (ag_ >= 3) & (ag_ / np.maximum(ag_ + fr_, 1) >= 0.5) & (az_.sum(1) >= 2); I = fine[kf_]; print(f"[{name}] ④ 1 cm 칸 {len(Cf)} → 남김 {len(I)} ({time.time() - t0:.0f}초)", flush=True)
    ev_, ef_, ec_ = np.zeros((0, 3)), np.zeros((0, 3), int), np.zeros((0, 3))
    if len(I) >= 20:
        # 균열 잇기(사용자: "균열이 있는 거 좀 매끄럽게 이을 수 없나"): 칸이 끊긴 자리(다리 토막 사이 · 새 다리와 좌석 · 바퀴 사이)를 곧은 다리로 이음
        #  ① 조각끼리: 두 조각의 가장 가까운 칸이 BR 칸(5 cm) 안이면 그 사이를 반지름 1 칸 선으로 채움.
        #     BL 칸(15 cm) 안이라도 두 조각이 한 줄로 나란하면(각 조각의 긴 방향 · 잇는 방향이 ANG 도 안, 둘 다 길쭉함) 이음 — 5 cm 만으로는 눈에 띄는 균열(10 ~ 15 cm)이 그대로였다
        #  ② 있던 메쉬까지: 조각의 가장 가까운 칸이 있던 메쉬 면(지금 장면의 정점)에서 BM 칸(4 cm) 안이고 1.5 칸보다 멀면 그 면까지 선으로 채움
        from scipy.spatial import cKDTree as _KD
        BR, BM, BL, ANG = 5, 4, 15, 30.0; Iset = set(map(tuple, I)); lo0 = I.min(0); gb = np.zeros(I.max(0) - lo0 + 1, bool); gb[tuple((I - lo0).T)] = True; labc, nc_ = ndi.label(gb, structure=np.ones((3, 3, 3)))
        comp = labc[tuple((I - lo0).T)]; TK = _KD(I); add = []; nb_ = np.argwhere(np.ones((3, 3, 3))) - 1
        def line(a_, b_):
            n_ = int(np.ceil(np.abs(b_ - a_).max())) + 1
            for t_ in np.linspace(0, 1, n_ + 1):
                q_ = np.round(a_ + (b_ - a_) * t_).astype(int); add.extend(map(tuple, q_ + nb_[np.abs(nb_).sum(1) <= 1]))
        axes_ = {}
        for c_ in range(1, nc_ + 1):
            Q_ = I[comp == c_].astype(float)
            if len(Q_) >= 4:
                ev_v, evec = np.linalg.eigh(np.cov((Q_ - Q_.mean(0)).T)); axes_[c_] = (evec[:, -1], ev_v[-1] > 4 * max(ev_v[-2], 1e-6) and np.ptp(Q_ @ evec[:, -1]) >= 4)
        def aligned(x_, y_, d_vec):
            if x_ not in axes_ or y_ not in axes_ or not (axes_[x_][1] and axes_[y_][1]): return False
            u_ = d_vec / max(np.linalg.norm(d_vec), 1e-9); c_ = np.cos(np.radians(ANG)); return abs(u_ @ axes_[x_][0]) > c_ and abs(u_ @ axes_[y_][0]) > c_
        pairs = TK.query_pairs(BL, output_type="ndarray"); bridged = 0
        if len(pairs):
            ca_, cb_ = comp[pairs[:, 0]], comp[pairs[:, 1]]; m_ = ca_ != cb_; best = {}
            for (i_, j_), x_, y_ in zip(pairs[m_], ca_[m_], cb_[m_]):
                key = (min(x_, y_), max(x_, y_)); d_ = float(np.linalg.norm(I[i_] - I[j_]))
                if key not in best or d_ < best[key][0]: best[key] = (d_, i_, j_)
            for (x_, y_), (d_, i_, j_) in best.items():
                if d_ <= BR or aligned(x_, y_, (I[j_] - I[i_]).astype(float)): line(I[i_].astype(float), I[j_].astype(float)); bridged += 1
        VV = np.asarray(G["Visual"][0]); drop_ = np.load(os.path.join(src, "visual_drop.npy")); keepv = np.zeros(len(VV), bool); keepv[np.unique(G["Visual"][1][~drop_])] = True
        Pm = VV[keepv] / FV; inb = ((Pm >= I.min(0) - BM) & (Pm <= I.max(0) + BM)).all(1); Pm = Pm[inb]; tied = 0
        if len(Pm):
            TM = _KD(Pm)
            for c_ in range(1, nc_ + 1):
                J = np.flatnonzero(comp == c_)
                if not len(J): continue
                d_, k_ = TM.query(I[J] + 0.5, distance_upper_bound=BM); j0 = int(np.argmin(d_))
                if np.isfinite(d_[j0]) and d_[j0] > 1.5: line(I[J[j0]].astype(float), Pm[k_[j0]] - 0.5); tied += 1
        if add: I = np.unique(np.vstack([I, np.array(add)]), axis=0)
        print(f"[{name}] ④ 균열 잇기: 조각끼리 {bridged} · 있던 메쉬까지 {tied} (조각 {nc_})", flush=True)
        lo_ = I.min(0) - 3; g = np.zeros(I.max(0) - lo_ + 4, np.float32); g[tuple((I - lo_).T)] = 1.0; g = ndi.gaussian_filter(g, 0.6)
        lab_, n_ = ndi.label(g > 0.42, structure=np.ones((3, 3, 3))); sz = ndi.sum(np.ones_like(g), lab_, range(1, n_ + 1)); small = np.isin(lab_, 1 + np.flatnonzero(sz < 8)); g[small] = 0       # 8칸 안 되는 조각은 칸 단계에서 뺌
        vtx, fac, _, _ = marching_cubes(g, 0.42); P = (vtx + lo_ + 0.5) * FV; fac = fac[:, ::-1].copy()                                   # 겉면 기준: 처음 0.8 · 0.25 는 실제 다리(지름 2 cm)보다 두껍고 울퉁불퉁한 '소시지'가 됐다
        # (Open3D 로 조각 거르기 · 다듬기를 하던 것은 겉면 기준을 바꾸자 프로그램이 죽어(Segmentation fault) 뺌 — 가우스 흐림이 이미 다듬음)
        acc = [[] for _ in range(len(P))]                                                                  # 색: 보인 키프레임 사진의 가운데값
        for k in ks[::2]:
            T = cam["T"][k]; zm = F_[k][0]; X = (P - T[:3, 3]) @ T[:3, :3]; z = X[:, 2]; ok = z > 0.2; u = np.zeros(len(P), int); v = np.zeros(len(P), int)
            u[ok] = (fx * X[ok, 0] / z[ok] + cx).astype(int); v[ok] = (fy * X[ok, 1] / z[ok] + cy).astype(int); ok &= (u >= 0) & (v >= 0) & (u < w) & (v < h)
            i = np.flatnonzero(ok); i = i[z[i] < zm[v[i], u[i]] + 0.03]
            if not len(i): continue
            im = cv2.imread(cam["color"][k])[:, :, ::-1]; sx = im.shape[1] / w
            for j_, c_ in zip(i, im[np.clip((v[i] * sx).astype(int), 0, im.shape[0] - 1), np.clip((u[i] * sx).astype(int), 0, im.shape[1] - 1)]): acc[j_].append(c_)
        col = np.array([np.median(a_, 0) / 255.0 if a_ else [0.5, 0.5, 0.5] for a_ in acc]); ev_, ef_, ec_ = P, fac, col
    if os.path.isdir(REB): shutil.rmtree(REB)
    shutil.copytree(src, REB); r_ = json.load(open(os.path.join(REB, "result.json"), encoding="utf-8"))
    if len(ef_): np.savez(os.path.join(REB, f"extra_{len(_g.glob(os.path.join(REB, 'extra_*.npz'))):03d}.npz"), v=ev_.astype(np.float32), f=ef_.astype(np.int64), c=np.clip(ec_, 0, 1).astype(np.float32))
    r_["missing_rebuild"] = dict(zones=len(zones), fine_voxels=int(len(I)), faces=int(len(ef_))); json.dump(r_, open(os.path.join(REB, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
    print(f"[{name}] ④ 덧붙인 면 {len(ef_)} → {REB} ({time.time() - t0:.0f}초)", flush=True)
print(f"[{name}] 끝 {time.time() - t0:.0f}초")
