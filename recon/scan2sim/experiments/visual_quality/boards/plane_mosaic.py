"""평평한 판(벽 · 천장)의 텍스처를 파노라마처럼 이어 붙여 다시 만듦 — 모양 · uv 는 그대로, 그림만 바꿈.
python plane_mosaic.py <작업> <vt 출력(바탕)> <새 출력> --sheets=13[,0,7] [--nmax=60] [--yolo] [--front=0.2]
  기본값 = 연구실 천장에서 실제 사진과 견주어 확인한 것(README "평평한 판"). 바닥 · 벽에 해 본 것(확실히 낫지 않음): --kcov=3 --qblur=2 --clip=0.97 --edge=0.3 --guard=0.25 --inset=0.25
사용자: "천장은 거의 하나의 평면인데 너가 만든 건 너무 지저분하잖아, 벽면도 거의 평면인데 텍스처가 이상하잖아."
지금까지: 벽 판은 사진에서 잔무늬만 · 넓은 색은 엔진 메쉬 색(얼룩)을 따랐고, 천장은 사진 수십 장의 가운데값 — 사진이 몇 cm 씩 어긋나 흐려지고 얼룩.
방법(파노라마 이어 붙이기와 같음, OpenCV stitching 의 부품):
 1) 사진 고르기: 판을 10 cm 칸으로 나눠, 정면도² / 거리² × 선명도(카메라가 빨리 돌면 흔들림 — 자세로 계산)가 큰 사진을 칸을 많이 덮는 순서로 nmax 장까지.
 2) 고른 사진을 판 위로 펴기(텍셀 → 3D → 사진 화소). LiDAR 깊이가 판과 맞는 화소만(앞의 물건 · 프로젝터 빼기), --yolo 면 사람 화소도 뺌.
 3) 판 위에서 2D 로 맞추기: 겹치는 사진 쌍마다 ECC(평행 이동)로 어긋남을 재고, 모든 쌍을 함께 최소제곱으로 풀어 사진마다 옮김(튀는 쌍은 빼며 3번).
    평면 위 2D 이동은 잘 정해진다(6 자유도 자세 고치기는 과적합이었다 — pose_color.py).
 4) 밝기 맞추기: 겹친 곳의 평균 색 비로 사진마다 RGB 배율(로그 최소제곱).
 5) 한 자리엔 한 사진: 그 자리에서 화질이 가장 좋은 사진의 60 % 넘는 사진만 후보, 그래프 컷으로 이음매를 사진이 가장 비슷한 곳에 → 다중 대역 섞기(MultiBandBlender).
 6) 사진이 못 본 텍셀은 지금 텍스처 그대로(경계 8 텍셀 섞음). 판 전체 밝기는 지금 텍스처의 가운데값에 맞춤(옆 판과 이어지게).
"""
import sys, os, json, shutil, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes"))
import numpy as np, cv2, vtc, views
from scipy.spatial.transform import Rotation as Rot
os.environ.pop("S2S_FRAME_SHIFT", None); cv2.ocl.setUseOpenCL(False)                                            # Intel GPU 의 OpenCL 에서 그래프 컷이 멈췄다
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
SHEETS = [int(x) for x in opt("sheets", "").split(",") if x]; NMAX_OPT = opt("nmax", ""); t0 = time.time()
KC = int(opt("kcov", 1))                                                                                 # 10 cm 칸마다 좋은 사진 이만큼 겹치게 고름(가장 좋은 한 장만 덮게 골랐더니 바닥 사진 60장이 서로 거의 안 겹쳐 가운데값이 안 먹혔다)
PART = int(opt("partners", 8))                                                                           # 2D 맞추기: 사진마다 가장 많이 겹친 짝 이만큼만(사진이 많을 때 시간)
GUARD = float(opt("guard", 0))                                                                           # >0: 지금 텍스처(①)와 넓은 밝기가 이 비율(로그) 넘게 다른 자리는 바꾸지 않음 — 물건 많은 바닥: 검은 물건 · 전선이 사진에 찍혀 덩어리가 됐다
INSET = float(opt("inset", 0))                                                                           # >0: 판 가장자리(물건 둘레 구멍 포함)에서 이 거리 안은 바꾸지 않음 — 의자 · 책상 둘레가 들쭉날쭉했다
QBLUR = float(opt("qblur", 0))                                                                            # 고를 때 화질을 흐리는 정도(1/4 해상도 칸, 2 = 4 cm). 0 = 안 흐림
CLIPL = float(opt("clip", 0.85))                                                                         # 자리마다 밝기 맞춤에서 뺄 '날아간' 화소(선형 빛). 처음엔 0.85(sRGB 약 237)라 흰 벽까지 빠져 벽에 밝은 조각이 남았다
EDGE_M = float(opt("edge", 0))                                                                         # 판 가장자리에서 이 거리 안은 밝기를 옆(지금 텍스처)에 자리마다 맞춤 — 바닥 판 경계가 옆 메쉬보다 밝아 들쭉날쭉한 경계가 보였다
KILL = float(opt("kill", 0.05))                                                                           # 판 바로 앞(카메라 쪽) 이 거리 안의, 판과 같은 방향인 엔진 메쉬 면은 지움 — 조명 둘레에서 LiDAR 가 출렁여 천장 1~2 cm 아래로 나온 메쉬가 판을 가려 회색 고리가 됐다
FRONT = float(opt("front", 0.0))                                                                          # --front=0.2: 판보다 이만큼 넘게 가까워야 '앞의 물건'(천장: 조명 둘레 LiDAR 가 엉터리라 몇 cm 차이는 무시, 매달린 프로젝터는 20 cm 넘게 아래)
cam = vtc.cameras(job); rows = np.asarray(cam["row"]).astype(int); T = cam["T"]; KW = cam["K"]; FX, FY, CX, CY = np.array(KW[2:]) * (1920.0 / KW[0]); N = len(rows)
lin = lambda x: vtc.srgb2lin(np.clip(x, 0, 1)).astype(np.float32)
srgb = lambda x: np.clip(vtc.lin2srgb(np.clip(x, 0, None)), 0, 1).astype(np.float32)
YM = {}
if "--yolo" in sys.argv and os.path.exists(os.path.join(job, "yolo_masks.npz")):
    d_ = np.load(os.path.join(job, "yolo_masks.npz")); pm = np.unpackbits(d_["person"], axis=-1)[..., :256].astype(np.uint8)
    YM = {int(j): cv2.dilate(m, np.ones((5, 5), np.uint8)) > 0 for j, m in zip(d_["j"], pm) if m.any()}

# 흔들림: 키프레임 앞뒤 자세로 화면이 1/60 초에 몇 화소 움직이는지 → 선명도 무게
tt = np.asarray(cam.get("t", np.arange(N) / 10.0), float); C_ = T[:, :3, 3]; BLUR = np.zeros(N)
for j in range(N):
    a0, a1 = max(j - 1, 0), min(j + 1, N - 1); dt = max(tt[a1] - tt[a0], 1e-3)
    ang = np.linalg.norm(Rot.from_matrix(T[a0][:3, :3].T @ T[a1][:3, :3]).as_rotvec()); BLUR[j] = (ang / dt * FX + np.linalg.norm(C_[a1] - C_[a0]) / dt / 2.0 * FX) / 60.0
SHARP = 1.0 / (1.0 + (BLUR / 6.0) ** 2)
print(f"흔들림(1/60 초에 화소) 가운데 {np.median(BLUR):.1f} · 90 % {np.percentile(BLUR, 90):.1f}", flush=True)

def affine(V, F, UV):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); ar = np.linalg.norm(fn, axis=1); n0 = fn[np.argmax(ar)] / max(ar.max(), 1e-12)
    e1 = np.cross(n0, [0, 0, 1.0]) if abs(n0[2]) < 0.9 else np.cross(n0, [1.0, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n0, e1)
    X2 = np.c_[V @ e1, V @ e2]; A_ = np.c_[X2, np.ones(len(V))]; M = np.linalg.lstsq(A_, UV, rcond=None)[0]
    return (n0, e1, e2, float(np.median(V @ n0)), M) if np.abs(A_ @ M - UV).max() < 0.005 and np.all(np.abs(V @ n0 - np.median(V @ n0)) < 0.01) else None

def look(j, Q, n0, shape=None):
    """자리 Q 를 키프레임 j 에 비춤 → u, v(1920 기준), 보임, 화질"""
    c = T[j][:3, 3]; R = T[j][:3, :3]; X = (Q - c) @ R; z = X[:, 2]; zz = np.maximum(z, 1e-3); u = FX * X[:, 0] / zz + CX; v = FY * X[:, 1] / zz + CY
    sure = np.zeros(len(Q), bool)
    ok = (z > 0.3) & (u > 20) & (u < 1900) & (v > 20) & (v < 1420); d = Q - c; L = np.linalg.norm(d, axis=1); cosv = np.abs(d @ n0) / np.maximum(L, 1e-6); ok &= (L < 5.5) & (cosv > 0.3)
    if ok.any():
        D = vtc.read_depth(cam["depth"][j]); D = cv2.erode(np.where(D > 0.2, D, 99.0).astype(np.float32), np.ones((5, 5), np.uint8)); sd = D.shape[1] / 1920.0   # 둘레 2 칸 안에 더 가까운 것이 있으면 그것으로(선반 가장자리의 나무색이 벽에 번졌다)
        sd = D.shape[1] / 1920.0; dd = D[np.clip((v * sd).astype(int), 0, D.shape[0] - 1), np.clip((u * sd).astype(int), 0, D.shape[1] - 1)]
        ok &= ~((dd > 0.2) & (dd < 90) & (dd < z - np.maximum(0.05 + 0.02 * z, FRONT)))                                                 # LiDAR 가 판보다 가까이 잼 = 앞에 물건. (멀게 잰 것은 조명 패널 둘레의 엉터리 깊이 — 처음엔 이것도 뺐더니 조명마다 둥근 구멍)
        sure = ok & (dd < 90)                                                                              # 깊이가 있고 판보다 가깝지 않음 = 확실히 보임. 깊이가 없는 곳(검은 의자 다리 · 컴퓨터는 LiDAR 가 못 잼)은 '모름' — 처음엔 모름도 보임으로 써서 검은 물건이 바닥에 찍혔다
        if j in YM: ym = YM[j]; ok &= ~ym[np.clip((v * 192 / 1440).astype(int), 0, 191), np.clip((u * 256 / 1920).astype(int), 0, 255)]
    edge = np.clip(np.minimum.reduce([u, v, 1919 - u, 1439 - v]) / 150.0, 0.2, 1)
    q = (cosv ** 2 / np.maximum(L, 0.8) ** 2 * edge * SHARP[j]).astype(np.float32); q[~ok] = 0; sure &= ok
    return u.astype(np.float32), v.astype(np.float32), ok, q, sure

G = vtc.read_prims(vtc.usd_path(job)); V0_, F0_ = G["Visual"][0], G["Visual"][1]; DROP = np.load(os.path.join(src, "visual_drop.npy")).copy()
Vp_ = np.load(os.path.join(src, "visual_points.npy")) if os.path.exists(os.path.join(src, "visual_points.npy")) else V0_; killed = 0
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); stats = []; SC = None   # SC: 첫 판(가장 큰 판을 먼저)에서 정한 밝기 맞춤을 같은 면의 다른 판(구멍 메움 판)에도 그대로
RIDERS, DONE = {}, set()
for k in SHEETS:                                                                                          # 같은 평면(법선 · 거리 1 cm 안)의 판은 첫 판의 격자 하나로 이어 붙이고, 나머지는 거기서 색을 읽음(따로 하면 밝기 · 선명도가 달라 경계가 보였다)
    if k in DONE: continue
    dk = np.load(os.path.join(src, f"sheet_{k:03d}.npz")); afk = affine(dk["v"].astype(np.float64), dk["f"], dk["uv"].astype(np.float64))
    if afk is None: continue
    for r in SHEETS:
        if r == k or r in DONE: continue
        dr = np.load(os.path.join(src, f"sheet_{r:03d}.npz")); afr = affine(dr["v"].astype(np.float64), dr["f"], dr["uv"].astype(np.float64))
        if afr is not None and abs(abs(afr[0] @ afk[0]) - 1) < 0.01 and abs(np.median(dr["v"] @ afk[0]) - afk[3]) < 0.01: RIDERS.setdefault(k, []).append(r); DONE.add(r)
for k in SHEETS:
    if k in DONE: continue
    SC = None                                                                                              # 밝기 맞춤은 판(묶음)마다 — 처음 판 하나의 값을 모든 벽에 썼더니 벽마다 밝기가 달랐다
    t1 = time.time(); d = np.load(os.path.join(src, f"sheet_{k:03d}.npz")); V, F, UV = d["v"].astype(np.float64), d["f"], d["uv"].astype(np.float64); af = affine(V, F, UV)
    pth = os.path.join(out, f"sheet_{k:03d}.jpg"); old = cv2.imread(pth); th, tw = old.shape[:2]
    if af is None: print(f"판 {k}: 평면 · 1차 uv 가 아님 — 건너뜀", flush=True); continue
    n0, e1, e2, d0, M = af; Mi = np.linalg.inv(M[:2]); ts = float(np.linalg.norm(Mi[0]) / tw)
    def t2w(px, py):
        x2 = (np.c_[(px + 0.5) / tw, 1 - (py + 0.5) / th] - M[2]) @ Mi; return x2[:, :1] * e1 + x2[:, 1:] * e2 + d0 * n0
    cov = np.zeros((th, tw), np.uint8); cv2.fillPoly(cov, list(np.round(np.c_[UV[:, 0] * tw, (1 - UV[:, 1]) * th] * 16).astype(np.int32)[F]), 1, shift=4); cov = cov > 0
    cov_own = cov.copy()
    for r in RIDERS.get(k, []):                                                                            # 묶인 판의 자리도 이 격자에 그려 넣음
        dr = np.load(os.path.join(src, f"sheet_{r:03d}.npz")); Vr = dr["v"].astype(np.float64); uvr = np.c_[Vr @ e1, Vr @ e2, np.ones(len(Vr))] @ M; cr = np.zeros((th, tw), np.uint8)
        cv2.fillPoly(cr, list(np.round(np.c_[uvr[:, 0] * tw, (1 - uvr[:, 1]) * th] * 16).astype(np.int32)[dr["f"]]), 1, shift=4); cov |= cr > 0
    if RIDERS.get(k): print(f"  같은 면 판 {RIDERS[k]} 도 이 격자로 함께", flush=True)
    if KILL > 0:                                                                                           # 판을 가리는 엔진 메쉬 면 지우기
        kp = np.flatnonzero(~DROP); Fk = F0_[kp]; cen = Vp_[Fk].mean(1); fnk = np.cross(Vp_[Fk[:, 1]] - Vp_[Fk[:, 0]], Vp_[Fk[:, 2]] - Vp_[Fk[:, 0]])
        side = np.sign(np.median((C_ - d0 * n0) @ n0)); sd_ = ((cen @ n0) - d0) * side; par = np.abs(fnk @ n0) / np.maximum(np.linalg.norm(fnk, axis=1), 1e-12) > 0.7
        x2 = np.c_[cen @ e1, cen @ e2]; uvk = np.c_[x2, np.ones(len(cen))] @ M; px = (uvk[:, 0] * tw).astype(int); py = ((1 - uvk[:, 1]) * th).astype(int)
        inside = (px >= 0) & (px < tw) & (py >= 0) & (py < th); covd = cv2.dilate(cov.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0; inside[inside] = covd[py[inside], px[inside]]
        kk = (sd_ > -0.005) & (sd_ < KILL) & par & inside; DROP[kp[kk]] = True; killed += int(kk.sum()); print(f"  판을 가리는 엔진 면 지움 {int(kk.sum()):,}개", flush=True)
    # 1) 사진 고르기 (10 cm 칸)
    g = max(1, int(round(0.10 / ts))); gy, gx = np.mgrid[g // 2:th:g, g // 2:tw:g]; inn = cov[gy, gx]; gy, gx = gy[inn], gx[inn]; Qg = t2w(gx.ravel(), gy.ravel())
    QS = np.zeros((N, len(Qg)), np.float32)
    for j in range(0, N, 2): _, _, _, q_, s_ = look(j, Qg, n0); QS[j] = q_ * np.where(s_, 1.0, 0.1)        # 깊이로 확실히 본 곳을 더 쳐줌
    area = cov.sum() * ts * ts; nmax = int(NMAX_OPT) if NMAX_OPT else int(min(160, max(60, round(2.5 * area))))
    topk = np.zeros((KC, len(Qg)), np.float32); pick = []; qmax = QS.max(0)
    for _ in range(nmax):
        gain = np.maximum(QS - topk[0][None], 0).sum(1); gain[pick] = 0; j = int(np.argmax(gain))
        if gain[j] < 0.01 * KC * max(qmax.sum(), 1e-9) / nmax: break
        pick.append(j); topk[0] = np.maximum(topk[0], QS[j]); topk.sort(0)
    pick = sorted(pick); seen_g = (topk[-1] > 0).mean(); print(f"  사진 고름 {len(pick)}장 (판 {area:.0f} m², 칸마다 좋은 사진 {KC}장 목표 — {KC}장 다 찬 칸 {(topk[0] > 0).mean():.2f}) ({time.time() - t1:.0f}초)", flush=True)
    # 2) 판 위로 펴기 (전체 해상도 사진)
    fr = vtc.read_frames_exact(cam["video"], [rows[j] + views.VSHIFT for j in pick]); yy, xx = np.nonzero(cov); Qt = t2w(xx, yy)
    W_, Mk, Qm, Sm = [], [], [], []; s4 = 4; th4, tw4 = -(-th // s4), -(-tw // s4)
    for j in pick:
        im = fr.get(int(rows[j]) + views.VSHIFT)
        if im is None: continue
        u, v, ok, q, su = look(j, Qt, n0); sf_ = np.zeros((th, tw), np.float32); sf_[yy[su], xx[su]] = 1; Sm.append(cv2.resize(sf_, (tw4, th4), interpolation=cv2.INTER_AREA)); mx = np.full((th, tw), -1, np.float32); my = np.full((th, tw), -1, np.float32); mx[yy[ok], xx[ok]] = u[ok]; my[yy[ok], xx[ok]] = v[ok]
        w = cv2.remap(im, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT); m = np.zeros((th, tw), np.uint8); m[yy[ok], xx[ok]] = 255
        qm = np.zeros((th, tw), np.float32); qm[yy, xx] = q; W_.append(w); Mk.append(m); Qm.append(cv2.resize(qm, (tw4, th4), interpolation=cv2.INTER_AREA))
    del fr; nf = len(W_); print(f"판 {k}: {tw}×{th} 텍셀({ts * 100:.2f} cm) · 사진 {nf}장 · 10 cm 칸 가운데 사진이 본 것 {seen_g:.2f} ({time.time() - t1:.0f}초)", flush=True)
    if nf < 2: continue
    DBG = os.environ.get("S2S_MOS_DEBUG")
    if DBG: anyk = np.any(np.stack(Mk) > 0, 0); cv2.imwrite(os.path.join(DBG, f"s{k}_1_cov_seen.png"), (np.stack([cov & ~anyk, cov & anyk, cov], -1) * 255).astype(np.uint8)); print(f"  [진단] 판이 덮는 텍셀 {cov.sum():,} · 사진이 본 것 {(cov & anyk).sum() / max(cov.sum(), 1):.2f}", flush=True)
    # 3) 판 위에서 2D 맞추기 (반 해상도, 고주파 회색)
    hs = 2; hp = []
    for w in W_:
        gr = cv2.resize(cv2.cvtColor(w, cv2.COLOR_RGB2GRAY), (tw // hs, th // hs), interpolation=cv2.INTER_AREA).astype(np.float32); hp.append(gr - cv2.GaussianBlur(gr, (0, 0), 6))
    mh = [cv2.resize(m, (tw // hs, th // hs), interpolation=cv2.INTER_NEAREST) for m in Mk]; pairs = []
    bb = []
    for m in mh:
        ys_, xs_ = np.nonzero(m); bb.append((ys_.min(), ys_.max(), xs_.min(), xs_.max()) if len(ys_) else (1, 0, 1, 0))
    msz = [int((m > 0).sum()) for m in mh]; cand = []
    for i1 in range(nf):
        for i2 in range(i1 + 1, nf):
            a1, b1 = bb[i1], bb[i2]
            if a1[0] > b1[1] or b1[0] > a1[1] or a1[2] > b1[3] or b1[2] > a1[3]: continue
            so = int(((mh[i1] > 0) & (mh[i2] > 0)).sum())
            if so >= max(0.15 * min(msz[i1], msz[i2]), 4000): cand.append((i1, i2, so))
    byi = {}
    for c_ in cand: byi.setdefault(c_[0], []).append(c_); byi.setdefault(c_[1], []).append(c_)
    keepp = sorted({(c_[0], c_[1]) for lst in byi.values() for c_ in sorted(lst, key=lambda c_: -c_[2])[:PART]})
    print(f"  겹친 짝 후보 {len(cand)} → 맞출 짝 {len(keepp)}", flush=True)
    for i1, i2 in keepp:
        if True:
            ov = cv2.erode(((mh[i1] > 0) & (mh[i2] > 0)).astype(np.uint8), np.ones((9, 9), np.uint8))
            if ov.sum() < 0.15 * min((mh[i1] > 0).sum(), (mh[i2] > 0).sum()) or ov.sum() < 4000: continue
            ys, xs = np.nonzero(ov); y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
            wm = np.eye(2, 3, dtype=np.float32)
            try: cc, wm = cv2.findTransformECC(hp[i1][y0:y1, x0:x1], hp[i2][y0:y1, x0:x1], wm, cv2.MOTION_TRANSLATION, (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 60, 1e-4), ov[y0:y1, x0:x1], 5)
            except cv2.error: continue
            dd_ = wm[:, 2] * hs
            if cc > 0.25 and np.linalg.norm(dd_) * ts < 0.12: pairs.append((i1, i2, dd_, cc * np.sqrt(ov.sum())))
    Dsh = np.zeros((nf, 2)); print(f"  ECC 쌍 {len(pairs)} ({time.time() - t1:.0f}초)", flush=True)
    if pairs:
        wts = np.array([p[3] for p in pairs])
        for it in range(3):
            A_ = np.zeros((len(pairs) + 1, nf)); b_ = np.zeros((len(pairs) + 1, 2))
            for r, (i1, i2, dd_, _) in enumerate(pairs): A_[r, i2] = 1; A_[r, i1] = -1; b_[r] = dd_
            A_[-1] = 1.0 / nf; ww = np.r_[wts, wts.sum()][:, None]; Dsh = np.linalg.lstsq(A_ * np.sqrt(ww), b_ * np.sqrt(ww), rcond=None)[0]
            rr_ = np.linalg.norm(A_[:-1] @ Dsh - b_[:-1], axis=1); wts = np.array([p[3] for p in pairs]) / (1 + (rr_ / 2.0) ** 2)
        print(f"  2D 맞추기: 겹친 쌍 {len(pairs)} · 사진 옮김 가운데 {np.median(np.linalg.norm(Dsh, axis=1)) * ts * 100:.1f} cm · 최대 {np.linalg.norm(Dsh, axis=1).max() * ts * 100:.1f} cm · 맞춘 뒤 쌍 잔차 가운데 {np.median(rr_) * ts * 10:.1f} mm", flush=True)
    for i in range(nf):                                                                                    # B'(x) = B(x + d)
        Ma = np.float32([[1, 0, Dsh[i, 0]], [0, 1, Dsh[i, 1]]])
        W_[i] = cv2.warpAffine(W_[i], Ma, (tw, th), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP); Mk[i] = cv2.warpAffine(Mk[i], Ma, (tw, th), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP)
        Mk[i] = cv2.erode(Mk[i] | ((~cov).astype(np.uint8) * 255), np.ones((5, 5), np.uint8)) & (cov.astype(np.uint8) * 255)   # 사진 자기 가장자리만 깎음(판 가장자리는 그대로 — 좁은 구멍 메움 띠가 사라졌다)
    # 4) 밝기 맞추기 (겹친 곳, 선형 빛)
    L4 = [cv2.resize(lin(w.astype(np.float32) / 255), (tw4, th4), interpolation=cv2.INTER_AREA) for w in W_]; m4 = [cv2.resize(m, (tw4, th4), interpolation=cv2.INTER_NEAREST) > 0 for m in Mk]
    rows_, rhs, wq = [], [], []
    for i1 in range(nf):
        for i2 in range(i1 + 1, nf):
            ov = m4[i1] & m4[i2]
            if ov.sum() < 200: continue
            r = np.zeros(nf); r[i1] = 1; r[i2] = -1; rows_.append(r); rhs.append(np.log(np.median(L4[i2][ov], 0) + 1e-4) - np.log(np.median(L4[i1][ov], 0) + 1e-4)); wq.append(np.sqrt(ov.sum()))
    lg = np.zeros((nf, 3))
    if rows_:                                                                                              # 튀는 쌍(조명이 하얗게 날아간 겹침 등)은 무게를 줄이며 4번, 사진 하나의 배율은 ×0.4 ~ ×2.5 안
        R_ = np.vstack(rows_); B_ = np.clip(np.vstack(rhs), -np.log(3), np.log(3)); w0_ = np.array(wq); wr = w0_.copy()
        for it in range(4):
            A_ = np.vstack([R_, np.ones(nf) / nf, np.eye(nf) * 0.3]); b_ = np.vstack([B_, np.zeros(3), np.zeros((nf, 3))]); ww = np.r_[wr, w0_.sum(), np.full(nf, np.median(w0_))][:, None]
            lg = np.linalg.lstsq(A_ * np.sqrt(ww), b_ * np.sqrt(ww), rcond=None)[0]; r_ = np.abs(R_ @ lg - B_).mean(1); wr = w0_ / (1 + (r_ / 0.1) ** 2)
        clipped = (lg.mean(1) < np.log(0.4) + 1e-6) | (lg.mean(1) > np.log(2.5) - 1e-6); lg = np.clip(lg, np.log(0.4), np.log(2.5))
    else: clipped = np.zeros(nf, bool)
    gl = np.exp(lg.mean(1)); print(f"  밝기 배율 {gl.min():.2f} ~ {gl.max():.2f}", flush=True)
    # 4b) 자리마다 밝기 맞추기: 폰은 조명을 비추면 그 둘레를 그 사진 안에서만 어둡게 만든다(사진 하나에 배율 하나로는 못 고침 — 조명 둘레 회색 띠).
    #     8 cm 칸마다 '그 자리를 본 사진들의 가운데값'에 맞추는 넓은 밝기 비율(16 cm 로 흐림, ×0.6 ~ ×1.6)을 사진마다 곱함. 잔무늬는 그대로.
    s16 = 16; th16, tw16 = -(-th // s16), -(-tw // s16); Ls, Ms = [], []
    for i in range(nf):
        li = lin(W_[i].astype(np.float32) / 255) * np.exp(lg[i])[None, None]; W_[i] = (srgb(li) * 255 + 0.5).astype(np.uint8)
        m = (cv2.erode(Mk[i], np.ones((9, 9), np.uint8)) > 0) & (li.max(2) < CLIPL); y = li.mean(2) * m
        ms = cv2.resize(m.astype(np.float32), (tw16, th16), interpolation=cv2.INTER_AREA); ys = cv2.resize(y, (tw16, th16), interpolation=cv2.INTER_AREA)
        Ls.append(np.where(ms > 0.5, ys / np.maximum(ms, 1e-6), np.nan)); Ms.append(ms > 0.5)
    lg[:] = 0
    with np.errstate(all="ignore"):
        import warnings; warnings.simplefilter("ignore", RuntimeWarning); cons = np.nanmedian(np.stack(Ls), 0)
    rlev = []
    for i in range(nf):
        w = (Ms[i] & np.isfinite(cons)).astype(np.float32); r = np.where(w > 0, np.log(np.nan_to_num(cons) + 1e-4) - np.log(np.nan_to_num(Ls[i]) + 1e-4), 0).astype(np.float32)
        n1, d1 = cv2.GaussianBlur(r * w, (0, 0), 2), cv2.GaussianBlur(w, (0, 0), 2); n2, d2 = cv2.GaussianBlur(r * w, (0, 0), 8), cv2.GaussianBlur(w, (0, 0), 8)
        rs = np.where(d1 > 0.05, n1 / np.maximum(d1, 1e-6), np.where(d2 > 0.01, n2 / np.maximum(d2, 1e-6), 0)); rs = np.clip(rs, np.log(0.6), np.log(1.6)); rlev.append(float(np.abs(rs[w > 0]).mean()) if w.any() else 0)
        W_[i] = (srgb(lin(W_[i].astype(np.float32) / 255) * np.exp(cv2.resize(rs, (tw, th), interpolation=cv2.INTER_LINEAR))[..., None]) * 255 + 0.5).astype(np.uint8)
    L4 = [cv2.resize(lin(w.astype(np.float32) / 255), (tw4, th4), interpolation=cv2.INTER_AREA) for w in W_]
    print(f"  자리마다 밝기 맞춤: 사진마다 평균 {np.mean(np.exp(rlev)):.3f} 배 · 가장 큰 사진 {np.exp(max(rlev)):.2f} 배", flush=True)
    # 5) 후보 줄이기 · 그래프 컷 이음매 · 다중 대역 섞기
    Q4 = np.stack(Qm); Q4 = np.stack([cv2.warpAffine(Q4[i], np.float32([[1, 0, Dsh[i, 0] / s4], [0, 1, Dsh[i, 1] / s4]]), (tw4, th4), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP) for i in range(nf)])
    Q4 *= np.stack(m4)
    # 화질 = 그 자리에서 실제로 보이는 잔무늬의 세기(사진마다 판 위에서 잼) — 흔들린 · 초점 나간 사진은 잔무늬가 약하다.
    # (처음엔 카메라 움직임으로 흔들림을 어림했더니 흐린 사진이 골라져 천장에 회색 흐린 띠가 생겼다)
    E4 = np.zeros_like(Q4)
    for i in range(nf):
        gq = cv2.cvtColor(W_[i], cv2.COLOR_RGB2GRAY).astype(np.float32); hpf = gq - cv2.GaussianBlur(gq, (0, 0), 1.5); mi = cv2.erode(Mk[i], np.ones((7, 7), np.uint8)) > 0
        en = cv2.GaussianBlur(hpf * hpf * mi, (0, 0), 6) / np.maximum(cv2.GaussianBlur(mi.astype(np.float32), (0, 0), 6), 1e-3) / np.maximum(cv2.GaussianBlur(gq, (0, 0), 6), 20) ** 2
        E4[i] = cv2.resize(en, (tw4, th4), interpolation=cv2.INTER_AREA) * (cv2.resize(mi.astype(np.uint8), (tw4, th4), interpolation=cv2.INTER_NEAREST) > 0)
    E4[clipped] = 0                                                                                        # 밝기 배율이 끝에 닿은 사진은 못 믿음
    S4 = np.stack([cv2.warpAffine(Sm[i], np.float32([[1, 0, Dsh[i, 0] / s4], [0, 1, Dsh[i, 1] / s4]]), (tw4, th4), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP) for i in range(nf)]) > 0.5
    S4 &= np.stack(m4); anys = S4.any(0); Q4 = np.where(anys[None] & ~S4, 0, Q4)
    print(f"  깊이로 확실히 본 사진이 있는 자리 {anys[np.stack(m4).any(0)].mean():.2f} (나머지는 깊이 없는 사진으로)", flush=True)
    Q4 = np.sqrt(np.maximum(Q4, 0)) ** 0.5 * E4 * (Q4 > 0); keep4 = (Q4 >= 0.7 * Q4.max(0, keepdims=True)) & (Q4 > 0)
    print(f"  잔무늬 세기로 화질 · 밝기 배율이 끝에 닿아 뺀 사진 {int(clipped.sum())}장", flush=True)
    imgs4 = [(srgb(L4[i] * np.exp(lg[i])[None, None]) * 255).astype(np.float32) for i in range(nf)]
    if opt("blend", "median") == "median":                                                                 # 맞춘 사진 여러 장의 가운데값: 이음매 · 밝기 조각이 없음. 자리마다 잔무늬가 가장 선명한 사진의 50 % 넘는 것 중 위 5장
        Qs_ = np.stack([cv2.GaussianBlur(q_, (0, 0), QBLUR) for q_ in Q4]) * (Q4 > 0) if QBLUR > 0 else Q4                         # 화질을 4 cm 로 흐려서 고름 — 무늬 없는 흰 벽은 잔무늬 세기가 잡음뿐이라 고른 사진이 2 cm 칸마다 바뀌어 계단 모양 경계가 생겼다
        Qf = Qs_ / np.maximum(Qs_.max(0, keepdims=True), 1e-12); rank = np.argsort(-Qf, 0); top = np.zeros_like(Qf, bool)
        for r_ in range(min(5, nf)): np.put_along_axis(top, rank[r_:r_ + 1], True, 0)
        top &= (Qf >= 0.5) & (Q4 > 0); none = ~top.any(0); top[:, none] = np.stack(m4)[:, none]           # 좋은 사진이 없는 자리(사진 가장자리에서만 본 곳)는 본 사진 아무거나 — 처음엔 삼각형 구멍
        mos = np.zeros((th, tw, 3), np.uint8); mm = np.zeros((th, tw), np.uint8)
        for y0 in range(0, th, 96):
            y1 = min(y0 + 96, th); y04, y14 = y0 // s4, -(-y1 // s4)
            sel = [i for i in range(nf) if top[i, y04:y14].any()]
            if not sel: continue
            st = np.full((len(sel), y1 - y0, tw, 3), np.nan, np.float32)
            for q_, i in enumerate(sel):
                tp = cv2.resize(top[i, y04:y14].astype(np.uint8), (tw, (y14 - y04) * s4), interpolation=cv2.INTER_NEAREST)[(y0 - y04 * s4):(y0 - y04 * s4) + (y1 - y0)] > 0
                ok_ = tp & (Mk[i][y0:y1] > 0); st[q_][ok_] = W_[i][y0:y1][ok_]
            with np.errstate(all="ignore"): md = np.nanmedian(st, 0)
            got = np.isfinite(md[..., 0]); mos[y0:y1][got] = np.clip(md[got], 0, 255).astype(np.uint8); mm[y0:y1][got] = 255
            miss = cov[y0:y1] & ~got                                                                       # 좁은 띠(구멍 메움 판)는 1/4 해상도 고르기에서 사라짐 → 본 사진 모두의 가운데값(전체 해상도)
            if miss.any():
                sa = [i for i in range(nf) if (Mk[i][y0:y1][miss] > 0).any()]
                if sa:
                    st2 = np.full((len(sa), int(miss.sum()), 3), np.nan, np.float32)
                    for q_, i in enumerate(sa): okm = Mk[i][y0:y1][miss] > 0; st2[q_][okm] = W_[i][y0:y1][miss][okm]
                    with np.errstate(all="ignore"): md2 = np.nanmedian(st2, 0)
                    g2 = np.isfinite(md2[:, 0]); yy2, xx2 = np.nonzero(miss); mos[y0 + yy2[g2], xx2[g2]] = np.clip(md2[g2], 0, 255).astype(np.uint8); mm[y0 + yy2[g2], xx2[g2]] = 255
        mos = mos[:, :, ::-1].copy(); have = (mm > 0) & cov
        if DBG: cv2.imwrite(os.path.join(DBG, f"s{k}_2_have.png"), (np.stack([cov & ~have, cov & have, cov], -1) * 255).astype(np.uint8))
        print(f"  가운데값 섞기 ({time.time() - t1:.0f}초)", flush=True)
    else:
        if opt("seam", "gc") == "gc":                                                                          # 그래프 컷: 이음매를 두 사진이 가장 비슷한 곳에(느림 — 사진 44장에 수 분)
            msk4 = [cv2.UMat((keep4[i] * 255).astype(np.uint8)) for i in range(nf)]
            print(f"  이음매 찾는 중 ({time.time() - t1:.0f}초)", flush=True); sf = cv2.detail_GraphCutSeamFinder("COST_COLOR_GRAD"); msk4 = sf.find(imgs4, [(0, 0)] * nf, msk4); print(f"  이음매 ({time.time() - t1:.0f}초)", flush=True)
        else:                                                                                                  # --seam=q: 자리마다 화질이 가장 좋은 사진, 이웃 칸과 같은 사진을 좋아하게(빠름)
            CG = np.where(keep4, -np.log(Q4 / np.maximum(Q4.max(0, keepdims=True), 1e-12) + 1e-4), np.inf).astype(np.float32); okp = np.isfinite(CG).any(0)
            lab = np.where(okp, np.argmin(CG, 0), -1)
            for it in range(6):
                pad = np.pad(lab, 1, constant_values=-1); nb = [pad[:-2, 1:-1], pad[2:, 1:-1], pad[1:-1, :-2], pad[1:-1, 2:]]; nn_ = sum((x_ >= 0).astype(np.float32) for x_ in nb)
                tot = np.stack([CG[i] + 0.7 * (nn_ - sum((x_ == i).astype(np.float32) for x_ in nb)) for i in range(nf)]); lab = np.where(okp, np.argmin(tot, 0), -1)
            msk4 = [((lab == i) * 255).astype(np.uint8) for i in range(nf)]; print(f"  이음매(화질) ({time.time() - t1:.0f}초)", flush=True)
        bl = cv2.detail_MultiBandBlender(0, 5); bl.prepare((0, 0, tw, th))
        for i in range(nf):
            sm = cv2.resize(msk4[i].get() if isinstance(msk4[i], cv2.UMat) else msk4[i], (tw, th), interpolation=cv2.INTER_NEAREST); sm = cv2.dilate(sm, np.ones((3, 3), np.uint8)) & Mk[i]
            img = srgb(lin(W_[i].astype(np.float32) / 255) * np.exp(lg[i])[None, None]); bl.feed((img[:, :, ::-1] * 255).astype(np.int16), sm, (0, 0))
        mos, mm = bl.blend(None, None); mos = np.clip(mos, 0, 255).astype(np.uint8); have = (mm > 0) & cov
    # 6) 지금 텍스처와 합치기
    if have.sum() > 100:
        if SC is None:
            sc = np.median(old[have].astype(np.float32), 0) / np.maximum(np.median(mos[have].astype(np.float32), 0), 1)       # 판 전체 밝기는 지금 텍스처에 맞춤(옆 판과 이어지게)
            SC = np.exp(np.clip(np.log(sc), -0.3, 0.3))
        gsc = np.log(SC)[None, None] * np.ones((th, tw, 1), np.float32)
        if EDGE_M > 0:                                                                                     # 판 가장자리(옆 메쉬와 닿는 곳)는 지금 텍스처의 넓은 밝기(20 cm 흐림)에 맞춤 → 안쪽으로 갈수록 판 전체 배율
            s8 = 8; hv8 = cv2.resize(have.astype(np.float32), (tw // s8, th // s8), interpolation=cv2.INTER_AREA); sg = 0.20 / (ts * s8)
            o8 = cv2.resize(old.astype(np.float32) * have[..., None], (tw // s8, th // s8), interpolation=cv2.INTER_AREA); m8 = cv2.resize(mos.astype(np.float32) * have[..., None], (tw // s8, th // s8), interpolation=cv2.INTER_AREA)
            bh = cv2.GaussianBlur(hv8, (0, 0), sg) + 1e-6; lo_ = np.log(cv2.GaussianBlur(o8, (0, 0), sg) / bh[..., None] + 1) - np.log(cv2.GaussianBlur(m8, (0, 0), sg) / bh[..., None] + 1)
            lo_ = np.clip(lo_, np.log(SC)[None, None] - 0.4, np.log(SC)[None, None] + 0.4); lo_ = cv2.resize(lo_.astype(np.float32), (tw, th), interpolation=cv2.INTER_LINEAR)
            dist = cv2.distanceTransform(cov.astype(np.uint8), cv2.DIST_L2, 3) * ts; we_ = np.exp(-dist / EDGE_M)[..., None]; gsc = gsc * (1 - we_) + lo_ * we_
        mos = np.clip(mos.astype(np.float32) * np.exp(gsc), 0, 255)
    al = np.clip(cv2.distanceTransform((have | ~cov).astype(np.uint8), cv2.DIST_L2, 3) / 8.0, 0, 1)[..., None]   # 사진이 못 본 곳과의 경계에서만 섞음(판 가장자리에서 섞었더니 좁은 구멍 메움 띠가 옛 텍스처로 남았다)
    if INSET > 0:                                                                                          # 가장자리 안쪽 INSET 부터 10 cm 에 걸쳐 바꿈
        dist_ = cv2.distanceTransform(np.pad(cov, 1).astype(np.uint8), cv2.DIST_L2, 3)[1:-1, 1:-1] * ts; al = al * np.clip((dist_ - INSET) / 0.10, 0, 1)[..., None]
    if GUARD > 0:                                                                                          # ①과 넓은 밝기(1.5 cm 흐림)가 크게 다른 자리 → ① 그대로(경계 2 cm 섞음)
        bm = cv2.GaussianBlur(cv2.cvtColor(np.clip(mos, 0, 255).astype(np.uint8), cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 0.015 / ts); bo = cv2.GaussianBlur(cv2.cvtColor(old, cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 0.015 / ts)
        bad = (np.abs(np.log((bm + 8) / (bo + 8))) > GUARD).astype(np.uint8); bad = cv2.dilate(bad, np.ones((5, 5), np.uint8))
        al = al * (1 - np.clip(cv2.GaussianBlur(bad.astype(np.float32), (0, 0), 0.02 / ts) * 2, 0, 1))[..., None]
    if INSET > 0 or GUARD > 0: print(f"  바꾼 곳(판의) {float((al[..., 0] > 0.5)[cov].mean()):.2f} — 나머지는 지금 텍스처 그대로", flush=True)
    new = (mos * al + old.astype(np.float32) * (1 - al) + 0.5).astype(np.uint8); cv2.imwrite(pth, new, [cv2.IMWRITE_JPEG_QUALITY, 94])
    for r in RIDERS.get(k, []):                                                                            # 묶인 판: 텍셀 → 3D → 이 판의 격자에서 읽음
        dr = np.load(os.path.join(src, f"sheet_{r:03d}.npz")); afr = affine(dr["v"].astype(np.float64), dr["f"], dr["uv"].astype(np.float64)); pr = os.path.join(out, f"sheet_{r:03d}.jpg"); oldr = cv2.imread(pr); thr, twr = oldr.shape[:2]
        n_r, e1r, e2r, d_r, Mr = afr; Mir = np.linalg.inv(Mr[:2]); yy_, xx_ = np.mgrid[0:thr, 0:twr]
        x2r = (np.c_[(xx_.ravel() + 0.5) / twr, 1 - (yy_.ravel() + 0.5) / thr] - Mr[2]) @ Mir; Qr = x2r[:, :1] * e1r + x2r[:, 1:] * e2r + d_r * n_r
        uvk = np.c_[Qr @ e1, Qr @ e2, np.ones(len(Qr))] @ M; mx_ = (uvk[:, 0] * tw - 0.5).reshape(thr, twr).astype(np.float32); my_ = ((1 - uvk[:, 1]) * th - 0.5).reshape(thr, twr).astype(np.float32)
        smp = cv2.remap(mos.astype(np.float32), mx_, my_, cv2.INTER_LINEAR); hv = cv2.remap(have.astype(np.uint8), mx_, my_, cv2.INTER_NEAREST) > 0
        covr = np.zeros((thr, twr), np.uint8); cv2.fillPoly(covr, list(np.round(np.c_[dr["uv"][:, 0] * twr, (1 - dr["uv"][:, 1]) * thr] * 16).astype(np.int32)[dr["f"]]), 1, shift=4); covr = covr > 0
        alr = np.clip(cv2.distanceTransform((hv | ~covr).astype(np.uint8), cv2.DIST_L2, 3) / 8.0, 0, 1)[..., None] * hv[..., None]
        cv2.imwrite(pr, (smp * alr + oldr.astype(np.float32) * (1 - alr) + 0.5).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 94]); print(f"  판 {r}: 판 {k} 의 격자에서 읽음 · 채운 비율 {hv[covr].mean():.2f}", flush=True)
    stats.append(dict(sheet=k, frames=nf, cover=round(float(have[cov].mean()), 3), pairs=len(pairs), shift_cm_median=round(float(np.median(np.linalg.norm(Dsh, axis=1)) * ts * 100), 2), s=round(time.time() - t1, 1)))
    print(f"  판 {k} 끝: 사진으로 채운 비율 {have[cov].mean():.2f} · {time.time() - t1:.0f}초", flush=True)
np.save(os.path.join(out, "visual_drop.npy"), DROP); res["plane_mosaic"] = stats; res["plane_mosaic_killed"] = killed; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
print(f"끝 · {time.time() - t0:.0f}초", flush=True)
