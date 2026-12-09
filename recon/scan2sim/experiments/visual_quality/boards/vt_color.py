"""방 전체 색 맞추기 — 같은 벽인데 자리마다 톤이 다른 것을 없앰.
python vt_color.py <작업> <vt 출력(바탕)> <새 출력> [--cell=0.05] [--nfr=500] [--sig=0.15] [--poses=<사진용 자세.npy>] [--every=N --kfoff=M] [--eval]
--poses: pose_color.py 가 푼 '사진을 읽을 때만' 쓰는 자세(깊이 검사는 원래 자세). --every/--kfoff: 키프레임 번호 % N == M 만 씀(자세를 풀 때 안 쓴 프레임으로 재기). --eval: 흩어짐만 재고 끝.
사용자: "같은 한 벽에도 톤이 아예 다른데 어떻게 통일하는 방법 없어? 색상 조정이 안 되나?"
원인: ① 폰이 영상 프레임마다 노출 · 화이트밸런스를 스스로 바꿈 ② 벽 · 바닥 판(vt.py)은 사진에서 잔무늬만 가져오고 넓은 톤은 엔진 메쉬 색(노출이 제각각인
  프레임들로 만든 것)을 12 cm 로 따랐다 → 그 얼룩이 그대로 판에 남음. 천장 굽기의 밝기 풀기는 천장 안에서만이었다.
방법(3D 스캔 색 입히기의 표준 — 전역 노출 맞춤, Waechter 외 2014 의 global adjustment 와 같은 생각):
 1) 표본: 판마다 5 cm 칸(텍스처를 칸으로 줄여 지금 색) + 엔진 메쉬 · 덧붙인 메쉬의 정점(4 cm 에 하나, 지금 정점 색).
 2) 영상 프레임 nfr 장(키프레임에서 고르게)에 표본을 비춤: 화면 안 · 6 m 안 · 정면도 0.3 넘게 · 그 프레임의 LiDAR 깊이와 맞는(가리지 않은) 것만. 색은 선형 빛으로.
 3) 프레임마다 RGB 배율 g_j 와 표본마다 진짜 색 a_i 를 함께 풂: log 색 = log a_i + g_j (튀는 값은 무게를 줄이며 10번, 배율 평균 = 1 — 방 전체 밝기는 프레임 평균).
 4) 바꾸는 것은 '넓은 톤'만: 판은 (맞춘 사진 색 / 지금 색) 을 15 cm 로 흐린 비율을 곱함(잔무늬 · 날카로운 경계는 지금 텍스처 그대로),
    정점 색 메쉬는 5 cm 칸마다 같은 비율을 12 cm 둘레로 모아 곱함. 밝기 비율은 방 전체 값의 ×1.35 안(--lim), 색(채널 사이) 비율은 60 cm 로 흐려 ±10 % 안(정점 ±6 %). 사진이 못 본 곳은 둘레 비율(없으면 방 전체 가운데값).
 결과: 판 sheet_*.jpg 다시 씀 · 엔진 메쉬 정점 색 = visual_colors.npy(sRGB, 보기 · 내보내기가 읽음) · extra_*.npz · backdrop.npz 의 색.
 엔진 메쉬 모양 · 지운 면 · 판 모양은 그대로. FloorFill · FloorPatch(바닥 밑 메움)는 안 건드림."""
import sys, os, json, glob, shutil, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes"))
import numpy as np, cv2, vtc, views
from scipy.spatial import cKDTree
from scipy import sparse
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
CELL, NFR, SIG = float(opt("cell", 0.05)), int(opt("nfr", 500)), float(opt("sig", 0.15)); t0 = time.time()
SW, SH = 480, 360
cam = vtc.cameras(job); TC = np.load(opt('poses', '')) if opt('poses', '') else None; rows = np.asarray(cam["row"]).astype(int); T = cam["T"]; KW = cam["K"]; FX, FY, CX, CY = np.array(KW[2:]) * (SW / KW[0])
G = vtc.read_prims(vtc.usd_path(job)); res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); drop = np.load(os.path.join(src, "visual_drop.npy"))
lin = lambda x: vtc.srgb2lin(np.clip(x, 0, 1)).astype(np.float32)
srgb = lambda x: np.clip(vtc.lin2srgb(np.clip(x, 0, None)), 0, 1).astype(np.float32)
def load_yolo(job, groups=("person",), grow=2):
    """yolo_masks.py 가 만든 키프레임별 마스크(192 × 256) → {키프레임 번호: 마스크}. 테두리를 grow 칸(≈ 15 화소) 넓힘(깊이 · 색 사진의 몇 cm 어긋남 · 머리카락)"""
    p = os.path.join(job, "yolo_masks.npz")
    if not os.path.exists(p): print("  --yolo: yolo_masks.npz 없음 — 빼지 않음", flush=True); return {}
    d = np.load(p); m = np.zeros((len(d["j"]), 192, 256), bool); k = np.ones((2 * grow + 1, 2 * grow + 1), np.uint8)
    for g in groups: m |= np.unpackbits(d[g], axis=-1)[..., :256].astype(bool)
    return {int(j): cv2.dilate(mi.astype(np.uint8), k) > 0 for j, mi in zip(d["j"], m) if mi.any()}
YM = load_yolo(job) if "--yolo" in sys.argv else {}                                                    # --yolo: YOLO 가 사람이라 본 화소는 색 표본에서 뺌


# ---- 1) 표본 ----
P_, N_, C_ = [], [], []                                                                                  # 자리 · 법선 · 지금 색(선형)
SHEETS = []                                                                                              # (번호, 그림 크기, 칸 크기 gs, (jj, ii), 표본 범위)
def add(P, N, C): s = sum(len(p) for p in P_); P_.append(P.astype(np.float32)); N_.append(N.astype(np.float32)); C_.append(C.astype(np.float32)); return slice(s, s + len(P))

def sheet_samples(V, F, UV, Gw, Gh):
    """판의 uv 칸(Gh × Gw, 줄 0 = v 1) 가운데 면이 덮은 칸 → (jj, ii, 3D 자리, 법선). uv 가 평면 하나의 1차식이면 한꺼번에, 아니면(상자) 면마다."""
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); ar = np.linalg.norm(fn, axis=1); n0 = fn[np.argmax(ar)] / max(ar.max(), 1e-12)
    flat = np.all(np.abs((V - V[F[0, 0]]) @ n0) < 0.01)
    if flat:
        e1 = np.cross(n0, [0, 0, 1.0]) if abs(n0[2]) < 0.9 else np.cross(n0, [1.0, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n0, e1)
        X2 = np.c_[V @ e1, V @ e2]; M = np.linalg.lstsq(np.c_[X2, np.ones(len(V))], UV, rcond=None)[0]
        if np.abs(np.c_[X2, np.ones(len(V))] @ M - UV).max() < 0.005:
            cov = np.zeros((Gh, Gw), np.uint8); pts = np.round(np.c_[UV[:, 0] * Gw, (1 - UV[:, 1]) * Gh] * 16).astype(np.int32)
            cv2.fillPoly(cov, list(pts[F]), 1, lineType=cv2.LINE_8, shift=4); jj, ii = np.nonzero(cov)
            uvc = np.c_[(ii + 0.5) / Gw, 1 - (jj + 0.5) / Gh]; x2 = (uvc - M[2]) @ np.linalg.inv(M[:2]); d0 = float(np.median(V @ n0))
            return jj, ii, x2[:, :1] * e1 + x2[:, 1:] * e2 + d0 * n0, np.repeat(n0[None], len(jj), 0)
    J, I, PP, NN = [], [], [], []; got = np.zeros((Gh, Gw), bool)
    for f, nf in zip(F, fn):
        if np.linalg.norm(nf) < 1e-12: continue
        q = np.c_[UV[f, 0] * Gw, (1 - UV[f, 1]) * Gh]; x0, y0 = np.floor(q.min(0)).astype(int); x1, y1 = np.ceil(q.max(0)).astype(int)
        x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, Gw), min(y1, Gh)
        if x1 <= x0 or y1 <= y0: continue
        yy, xx = np.mgrid[y0:y1, x0:x1]; pc = np.c_[xx.ravel() + 0.5, yy.ravel() + 0.5]; A = np.c_[q[1] - q[0], q[2] - q[0]]
        if abs(np.linalg.det(A)) < 1e-9: continue
        b = (pc - q[0]) @ np.linalg.inv(A).T; w = np.c_[1 - b.sum(1), b]; ins = (w > -0.02).all(1) & ~got[pc[:, 1].astype(int), pc[:, 0].astype(int)]
        if not ins.any(): continue
        j_, i_ = pc[ins, 1].astype(int), pc[ins, 0].astype(int); got[j_, i_] = True; J.append(j_); I.append(i_); PP.append(w[ins] @ V[f]); NN.append(np.repeat((nf / np.linalg.norm(nf))[None], ins.sum(), 0))
    if not J: return None
    return np.concatenate(J), np.concatenate(I), np.vstack(PP), np.vstack(NN)

skipped = []
for p in sorted(glob.glob(os.path.join(src, "sheet_*.npz"))):
    k = int(os.path.basename(p)[6:9]); d = np.load(p); V, F, UV = d["v"].astype(np.float64), d["f"], d["uv"].astype(np.float64)
    if len(F) == 0: continue
    tex = cv2.imread(p[:-4] + ".jpg")
    if tex is None: continue
    th, tw = tex.shape[:2]; i0 = int(np.argmax(np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1))); f = F[i0]
    A3 = np.c_[V[f[1]] - V[f[0]], V[f[2]] - V[f[0]]]; Au = np.c_[UV[f[1]] - UV[f[0]], UV[f[2]] - UV[f[0]]] * np.array([[tw], [th]])
    tpm = np.sqrt(abs(np.linalg.det(Au)) / max(np.linalg.norm(np.cross(A3[:, 0], A3[:, 1])), 1e-12))  # 텍셀 / m
    gs = max(1, int(round(CELL * tpm))); Gw, Gh = -(-tw // gs), -(-th // gs)
    r = sheet_samples(V, F, UV, Gw, Gh)
    if r is None or len(r[0]) < 20: skipped.append(k); continue
    jj, ii, P3, N3 = r; big = np.zeros((Gh * gs, Gw * gs, 3), np.float32); big[:th, :tw] = lin(tex[:, :, ::-1].astype(np.float32) / 255)
    cnt = np.zeros((Gh * gs, Gw * gs), np.float32); cnt[:th, :tw] = 1; Lg = big.reshape(Gh, gs, Gw, gs, 3).sum((1, 3)) / np.maximum(cnt.reshape(Gh, gs, Gw, gs).sum((1, 3)), 1)[..., None]
    SHEETS.append((k, (th, tw), gs, (Gh, Gw), (jj, ii), add(P3, N3, Lg[jj, ii])))
n_sheet = sum(len(p) for p in P_)

V0, F0, C0 = G["Visual"]; Vp = np.load(os.path.join(src, "visual_points.npy")) if os.path.exists(os.path.join(src, "visual_points.npy")) else V0
MESHES = [("Visual", Vp, F0[~drop], C0)] + [(os.path.basename(p)[:-4], *(lambda e: (e["v"], e["f"], e["c"]))(np.load(p))) for p in sorted(glob.glob(os.path.join(src, "extra_*.npz")))]
VOX = 0.04; vslices = []
for name, V, F, C in MESHES:
    if len(F) == 0: vslices.append(None); continue
    vn = np.zeros((len(V), 3)); fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    for c in range(3): np.add.at(vn, F[:, c], fn)
    used = np.unique(F); key = np.floor(V[used] / VOX).astype(np.int64); _, first = np.unique(key, axis=0, return_index=True); pick = used[first]
    vn = vn[pick] / np.maximum(np.linalg.norm(vn[pick], axis=1, keepdims=True), 1e-12); vslices.append((pick, add(V[pick], vn, lin(C[pick]))))
P = np.vstack(P_); NRM = np.vstack(N_); CUR = np.vstack(C_); NS = len(P)
if opt("checker", ""):                                                                                    # 검사용: 1 m 바둑판의 한쪽 칸 표본만(pose_color --checker 의 반대쪽)
    kc = np.floor(P[:, :2]).astype(int).sum(1) % 2 == (0 if opt("checker", "") == "even" else 1); P, NRM, CUR = P[kc], NRM[kc], CUR[kc]; NS = len(P)
print(f"표본 {NS:,}개 (판 {len(SHEETS)}장 칸 {n_sheet:,} · 정점 {NS - n_sheet:,}){' · uv 를 못 읽은 판 ' + str(skipped) if skipped else ''} ({time.time() - t0:.0f}초)", flush=True)


# ---- 2) 프레임에 비추기 ----
BS = 1.0; bk = np.floor(P / BS).astype(np.int64); bkey, binv = np.unique(bk, axis=0, return_inverse=True); binv = binv.ravel(); order = np.argsort(binv, kind="stable")
bstart = np.searchsorted(binv[order], np.arange(len(bkey) + 1)); bctr = (bkey + 0.5) * BS
N = len(cam["ids"]); step = int(opt('every', 0)) or max(1, int(np.ceil(N / NFR))); KF = list(range(int(opt('kfoff', step // 2)), N, step))
OBS_S, OBS_F, OBS_L, OBS_W, OBS_R = [], [], [], [], []; used_f = []; SMALL = {}; SHP = {}
def project(j, img):
    c = T[j][:3, 3]; R = T[j][:3, :3]; fw = R[:, 2]; dv = bctr - c; dist = np.linalg.norm(dv, axis=1)
    bs = np.flatnonzero((dist < 6.0 + 0.9) & (dv @ fw > -0.9))
    if not len(bs): return None
    idx = order[np.concatenate([np.arange(bstart[b], bstart[b + 1]) for b in bs])]
    X = (P[idx] - c) @ R; z = X[:, 2]; ok = z > 0.3; u = np.full(len(idx), -1.0); v = np.full(len(idx), -1.0)
    u[ok] = FX * X[ok, 0] / z[ok] + CX; v[ok] = FY * X[ok, 1] / z[ok] + CY; ok &= (u > 0.03 * SW) & (u < 0.97 * SW) & (v > 0.03 * SH) & (v < 0.97 * SH)
    d = P[idx] - c; L = np.linalg.norm(d, axis=1); cosv = np.abs((d * NRM[idx]).sum(1)) / np.maximum(L, 1e-6); ok &= (L < 6.0) & (cosv > 0.3)
    if ok.sum() < 200: return None
    D = vtc.read_depth(cam["depth"][j]); sd = D.shape[1] / SW; dd = D[np.clip((v * sd).astype(int), 0, D.shape[0] - 1), np.clip((u * sd).astype(int), 0, D.shape[1] - 1)]
    if j in YM: ok &= ~YM[j][np.clip((v * 192 / SH).astype(int), 0, 191), np.clip((u * 256 / SW).astype(int), 0, 255)]
    ok &= (dd > 0.2) & (np.abs(dd - z) < 0.04 + 0.015 * z)                                               # LiDAR 가 그 자리를 같은 거리로 잰 것만(가림 · 물체 테두리 빼기)
    if TC is not None:                                                                                    # 사진은 사진용 자세로 읽음(깊이 검사는 위에서 원래 자세로)
        Xc = (P[idx] - TC[j][:3, 3]) @ TC[j][:3, :3]; zc = np.maximum(Xc[:, 2], 1e-3); u = FX * Xc[:, 0] / zc + CX; v = FY * Xc[:, 1] / zc + CY
        ok &= (Xc[:, 2] > 0.3) & (u > 0.03 * SW) & (u < 0.97 * SW) & (v > 0.03 * SH) & (v < 0.97 * SH)
    io = np.flatnonzero(ok)
    if len(io) < 200: return None
    col = np.zeros((len(io), 3), np.float32)
    for c0 in range(0, len(io), 30000):
        ic = io[c0:c0 + 30000]; col[c0:c0 + len(ic)] = cv2.remap(img, u[ic].astype(np.float32)[:, None], v[ic].astype(np.float32)[:, None], cv2.INTER_LINEAR)[:, 0]
    good = (col.max(1) < 0.92) & (col.mean(1) > 0.004)                                                    # 하얗게 날아간 화소(조명 · 반사) · 너무 어두운 화소 빼기
    w = (cosv[io] ** 2 / np.maximum(L[io], 0.7) ** 2).astype(np.float32)
    rr = ((u[io] - CX) / (SW / 2)) ** 2 + ((v[io] - CY) / (SW / 2)) ** 2                                  # 화면 가운데에서 거리² (가장자리 어두워짐 시험용)
    return idx[io[good]], col[good], w[good], rr[good].astype(np.float32)

tr = 0.0
for c0 in range(0, len(KF), 80):
    ch = KF[c0:c0 + 80]; t1 = time.time(); fr = vtc.read_frames_exact(cam["video"], [rows[j] + views.VSHIFT for j in ch]); tr += time.time() - t1
    for j in ch:
        img = fr.get(int(rows[j]) + views.VSHIFT)
        if img is None: continue
        sm = cv2.GaussianBlur(cv2.resize(img, (SW, SH), interpolation=cv2.INTER_AREA), (0, 0), 0.8); r = project(j, lin(sm.astype(np.float32) / 255))
        if r is None: continue
        SMALL[j] = sm; SHP[j] = float(cv2.Laplacian(cv2.cvtColor(sm, cv2.COLOR_RGB2GRAY), cv2.CV_32F).var())
        fi = len(used_f); used_f.append(j); OBS_S.append(r[0].astype(np.int32)); OBS_F.append(np.full(len(r[0]), fi, np.int32)); OBS_L.append(np.log(r[1] + 1e-3)); OBS_W.append(r[2]); OBS_R.append(r[3])
    del fr
si, fi, lo, w0, rr = np.concatenate(OBS_S), np.concatenate(OBS_F), np.vstack(OBS_L), np.concatenate(OBS_W), np.concatenate(OBS_R); NF_ = len(used_f)
cnt = np.bincount(si, minlength=NS); print(f"프레임 {NF_}장에 비춤 (영상 읽기 {tr:.0f}초) · 본 것 {len(si):,}개 · 표본 가운데 사진이 본 것 {(cnt > 0).mean():.2f} · 2장 넘게 {(cnt > 1).mean():.2f} ({time.time() - t0:.0f}초)", flush=True)


LAM = float(opt("lam", 3))                                                                                # 대비 · 곡선을 '바꾸지 않음' 쪽으로 당기는 무게(흰 벽만 본 프레임은 대비를 정할 수 없음). 바둑판 검사: 200 → 3 → 1 로 약할수록 안 쓴 칸 흩어짐이 줄었다
side = (np.floor(P[:, :2]).astype(int).sum(1) % 2 == 0)[si]; LAM = float(opt("lam", 200))                                  # LAM: 대비 · 곡선을 '바꾸지 않음' 쪽으로 당기는 무게(흰 벽만 본 프레임은 대비를 정할 수 없음)
def solve_x(prm, wv, x0):
    g, ga, q, be = prm; base = lo - be[None] * rr[:, None]; x = x0.copy()
    for _ in range(4 if np.any(q) else 1):                                                            # l = g + γ x + q x² 를 x 에 대해 (가우스-뉴턴)
        xs = x[si]; d1 = ga[fi] + 2 * q[fi] * xs; r_ = base - g[fi] - ga[fi] * xs - q[fi] * xs ** 2
        x = x + np.stack([np.bincount(si, wv * d1[:, c] * r_[:, c], NS) / np.maximum(np.bincount(si, wv * d1[:, c] ** 2, NS), 1e-12) for c in range(3)], 1)
    return x
def fit(model, tr):
    """0 배율 · 1 + 대비(프레임마다 기울기) · 2 + 가장자리 어두워짐(방 전체) · 3 + 곡선(프레임마다 2차)"""
    g = np.zeros((NF_, 3)); ga = np.ones((NF_, 3)); q = np.zeros((NF_, 3)); be = np.zeros(3); rw_ = np.ones(len(si)); x = np.zeros((NS, 3))
    for it in range(15):
        wv = w0 * rw_ * tr; x = solve_x((g, ga, q, be), wv, x); xm = np.average(x[np.bincount(si, tr, NS) > 0], axis=0); x -= xm; g += ga * xm[None]   # 진짜 색을 가운데로(같은 모델)
        xs = x[si]; ok2 = tr & (np.bincount(si, tr, NS)[si] >= 2); ww = w0 * rw_ * ok2; base = lo - be[None] * rr[:, None]
        for c in range(3):
            cols = [np.ones(len(si))] + ([xs[:, c]] if model >= 1 else []) + ([xs[:, c] ** 2] if model >= 3 else []); kc = len(cols)
            yv = base[:, c] - (0 if model >= 1 else xs[:, c]); M = np.zeros((NF_, kc, kc)); bv = np.zeros((NF_, kc)); prior = np.array([0.0, 1.0, 0.0][:kc]); R = np.diag([0.0, LAM, LAM][:kc])
            for a1 in range(kc):
                bv[:, a1] = np.bincount(fi, ww * cols[a1] * yv, NF_)
                for a2 in range(kc): M[:, a1, a2] = np.bincount(fi, ww * cols[a1] * cols[a2], NF_)
            sol = np.linalg.solve(M + R[None] + np.eye(kc)[None] * 1e-6, (bv + (R @ prior)[None])[..., None])[..., 0]
            g[:, c] = sol[:, 0]
            if model >= 1: ga[:, c] = sol[:, 1]
            if model >= 3: q[:, c] = sol[:, 2]
        if model >= 2:
            r_ = lo - g[fi] - ga[fi] * xs - q[fi] * xs ** 2; rc = rr - np.average(rr, weights=ww + 1e-12)
            be = np.array([np.sum(ww * rc * r_[:, c]) / max(np.sum(ww * rc * rr), 1e-9) for c in range(3)])
        pred = g[fi] + ga[fi] * xs + q[fi] * xs ** 2 + be[None] * rr[:, None]; rw_ = 1.0 / (1.0 + (np.abs(lo - pred).mean(1) / 0.12) ** 2)
    return g, ga, q, be
if "--model-test" in sys.argv:                                                                            # 사진 보정 모델 견주기: 1 m 바둑판 한쪽 표본으로 프레임 값을 풀고, 다른 쪽에서 흩어짐을 잼
    side = (np.floor(P[:, :2]).astype(int).sum(1) % 2 == 0)[si]
    def score(prm, te):
        x = solve_x(prm, w0 * te, np.zeros((NS, 3))); g, ga, q, be = prm; xs = x[si]
        r_ = (lo - be[None] * rr[:, None] - g[fi] - ga[fi] * xs - q[fi] * xs ** 2).mean(1); mm = te & (np.bincount(si, te, NS)[si] >= 2); return float(np.median(np.abs(r_[mm])))
    names = ["M0 밝기 · 색 배율", "M1 + 대비", "M2 + 가장자리 어두워짐", "M3 + 곡선"]
    zero = (np.zeros((NF_, 3)), np.ones((NF_, 3)), np.zeros((NF_, 3)), np.zeros(3)); print(f"  보정 없음                 안 쓴 칸 흩어짐 {score(zero, ~side):.4f}", flush=True)
    for md in range(4):
        prm = fit(md, side); g_, ga_, q_, be_ = prm
        print(f"  {names[md]:24s} 안 쓴 칸 흩어짐 {score(prm, ~side):.4f} · 대비 5~95 % {np.percentile(ga_.mean(1), 5):.2f}~{np.percentile(ga_.mean(1), 95):.2f} · 화면 끝 밝기 {np.exp(be_.mean() * 1.56):.2f}", flush=True)
    sys.exit(0)

# ---- 3) 프레임마다 톤 곡선(밝기 · 대비 · 곡선, 색 채널마다) · 진짜 색 함께 풀기 ----
# 사용자: "밝기만 조절한다고 되는 게 아니라 대비, 화이트밸런스 등 전부 맞춰야". 모델 견주기(--model-test, 바둑판 안 쓴 칸): 배율만 → + 대비 · 곡선 에서
# 연구실 흩어짐 0.187 → 0.149, 복도 0.065 → 0.060. 가장자리 어두워짐은 0.95 ~ 1.0 이라 뺌.
def wmean(idx, x, w, n): return np.stack([np.bincount(idx, w * x[:, c], n) for c in range(3)], 1) / np.maximum(np.bincount(idx, w, n), 1e-12)[:, None]
multi = cnt[si] >= 2; allm = np.ones(len(si), bool)
def spread_m(prm):
    x_ = solve_x(prm, w0, np.zeros((NS, 3))); g_, ga_, q_, be_ = prm; xs_ = x_[si]; r_ = (lo - g_[fi] - ga_[fi] * xs_ - q_[fi] * xs_ ** 2).mean(1); return float(np.median(np.abs(r_[multi])))
ZERO = (np.zeros((NF_, 3)), np.ones((NF_, 3)), np.zeros((NF_, 3)), np.zeros(3)); s_before = spread_m(ZERO)
PRM = fit(3, allm); g, ga, q, _ = PRM
X = solve_x(PRM, w0, np.zeros((NS, 3))); xlo, xhi = np.percentile(X[cnt > 0], [1, 99], axis=0)
for c in range(3):                                                                                        # 곡선이 표본 범위 안에서 늘 오르게(기울기 ≥ 0.3 γ) — 아니면 사진 색을 거꾸로 풀 때 둘로 갈림
    for xe in (xlo[c], xhi[c]):
        bad = ga[:, c] + 2 * q[:, c] * xe < 0.3 * ga[:, c]; q[bad, c] = (0.3 * ga[bad, c] - ga[bad, c]) / (2 * xe) if abs(xe) > 1e-6 else 0
PRM = (g, ga, q, np.zeros(3)); X = solve_x(PRM, w0, X); s_after = spread_m(PRM)
nob = np.bincount(fi, minlength=NF_).astype(float); GR = ((g * nob[:, None]).sum(0) / nob.sum(), (ga * nob[:, None]).sum(0) / nob.sum(), (q * nob[:, None]).sum(0) / nob.sum())   # 기준 카메라 = 프레임 평균
lref = lambda x_: GR[0][None] + GR[1][None] * x_ + GR[2][None] * x_ ** 2
def calib(l_, f_):
    """프레임 f_ 의 사진 색(log 선형, N × 3) → 기준 카메라로 본 색(log). l = g + γ x + q x² 를 x 에 대해 풀고(뉴턴 3번) 기준 곡선에 넣음"""
    gg, aa, qq = g[f_], ga[f_], q[f_]; x_ = (l_ - gg) / np.maximum(aa, 1e-3)
    for _ in range(3): x_ = x_ - (gg + aa * x_ + qq * x_ ** 2 - l_) / np.maximum(aa + 2 * qq * x_, 0.05)
    return lref(np.clip(x_, xlo - 1, xhi + 1))
xs = X[si]; rw = 1.0 / (1.0 + (np.abs(lo - g[fi] - ga[fi] * xs - q[fi] * xs ** 2).mean(1) / 0.12) ** 2); wsum = np.bincount(si, w0 * rw, NS)
TGT = np.exp(lref(X)).astype(np.float32); seen = wsum > 0
if "--eval" in sys.argv:
    print(f"흩어짐(같은 자리를 본 프레임끼리, 톤 곡선 맞춘 뒤) {s_after:.4f} · 맞추기 전 {s_before:.4f} · 프레임 {NF_} · 2장 넘게 본 표본 {(cnt > 1).sum():,}", flush=True); sys.exit(0)
gl = np.exp(g.mean(1) - np.median(g.mean(1))); print(f"프레임 톤 곡선: 밝기 {np.percentile(gl, 5):.2f} ~ {np.percentile(gl, 95):.2f} · 대비 {np.percentile(ga.mean(1), 5):.2f} ~ {np.percentile(ga.mean(1), 95):.2f} (5 ~ 95 %) · 같은 자리 색 흩어짐 {s_before:.3f} → {s_after:.3f} ({time.time() - t0:.0f}초)", flush=True)


# ---- 4) 넓은 톤만 바꾸기 ----
def nblur(x, m, s): num = cv2.GaussianBlur(x * m[..., None], (0, 0), s); den = cv2.GaussianBlur(m, (0, 0), s); return num, den
okv = seen & (CUR.mean(1) > 0.004); gratio = np.exp(np.median(np.log(TGT[okv] + 1e-3) - np.log(CUR[okv] + 1e-3), 0))
LG, LIM = float(np.log(gratio).mean()), np.log(float(opt("lim", 1.35)))          # 자리마다 밝기 비율은 방 전체 값에서 ×1.35 안(광택 있는 검은 문이 사진의 반사 때문에 얼룩지게 밝아졌다)
print(f"방 전체 비율(가운데값, R G B) {np.round(gratio, 3).tolist()}", flush=True)
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); stat = []
for k, (th, tw), gs, (Gh, Gw), (jj, ii), sl in SHEETS:
    Tg = np.zeros((Gh, Gw, 3), np.float32); Lg = np.zeros((Gh, Gw, 3), np.float32); m = np.zeros((Gh, Gw), np.float32)
    ok = okv[sl]; Tg[jj[ok], ii[ok]] = TGT[sl][ok]; Lg[jj[ok], ii[ok]] = CUR[sl][ok]; m[jj[ok], ii[ok]] = np.clip(wsum[sl][ok] / np.median(wsum[okv]), 0.2, 1.0)
    sc = SIG / CELL; nt, d1 = nblur(Tg, m, sc); nl, _ = nblur(Lg, m, sc); rat = (nt + 1e-4) / (nl + 1e-4); have = d1 > 0.05
    lr = np.where(have[..., None], np.log(rat), 0).astype(np.float32); done = have.copy()
    for s2 in (3 * sc, 8 * sc):                                                                           # 사진이 못 본 칸: 둘레 비율을 넓게 흐려 채움
        if done.all(): break
        n2, d2 = nblur(lr, done.astype(np.float32), s2); new = ~done & (d2 > 0.02); lr[new] = (n2 / np.maximum(d2, 1e-6)[..., None])[new]; done |= new
    lr[~done] = np.log(gratio); Y = lr.mean(2, keepdims=True); cn, cd = nblur(lr - Y, np.ones((Gh, Gw), np.float32), 4 * sc)      # 밝기는 15 cm, 색(화이트밸런스)은 60 cm 로 넓게 · ±10 % 안에서만
    lr = np.clip(Y, LG - LIM, LG + LIM) + np.clip(cn / np.maximum(cd, 1e-6)[..., None], -0.1, 0.1)                          # (R · G · B 를 따로 15 cm 로 맞췄더니 사진이 적은 천장 끝이 분홍 · 초록으로 물들었다)
    big = cv2.resize(lr, (Gw * gs, Gh * gs), interpolation=cv2.INTER_LINEAR)[:th, :tw]
    pth = os.path.join(out, f"sheet_{k:03d}"); tex = cv2.imread(pth + ".jpg")[:, :, ::-1].astype(np.float32) / 255
    newt = srgb(lin(tex) * np.exp(big)); cv2.imwrite(pth + ".jpg", (newt[:, :, ::-1] * 255 + 0.5).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 92])
    stat.append(dict(sheet=k, seen=round(float(have.mean()), 2), ratio_p5_p95=np.round(np.exp(np.percentile(lr.mean(2), [5, 95])), 2).tolist()))


# ---- 4b) 판 다시 굽기: 톤 곡선으로 맞춘 사진에서 (사용자: "얼룩덜룩한 곳도 많고") ----
# 지금 판 텍스처는 사진을 자리마다 섞고, 사진마다 넓은 색을 엔진 메쉬 색(얼룩)에 억지로 맞춘 조각보 → 톤만 고쳐서는 조각 경계가 남음.
# 8 cm 칸마다 가장 좋은 사진 한 장(이웃 칸과 같은 사진을 좋아하게 — 큰 조각), 다른 사진들과 색이 크게 다른 사진은 뺌(사람 · 의자 다리 · 반사),
# 사진이 바뀌는 경계에서 두 사진의 색 차이를 반씩 나눠 둘레로 퍼뜨림(이음매 고르기, Waechter 외 2014). 사진이 못 본 텍셀은 위 4) 의 톤만 고친 텍스처 그대로.
# 천장(photobake_ceiling)은 깊이 모델로 프로젝터 유령을 뺀 굽기라 다시 굽지 않음.
def pushpull_f(val, known):
    lv = [(val * known[..., None], known.astype(np.float32))]
    while min(lv[-1][1].shape) > 2:
        c_, w_ = lv[-1]; sz = (max(w_.shape[1] // 2, 1), max(w_.shape[0] // 2, 1)); lv.append((cv2.resize(c_, sz, interpolation=cv2.INTER_AREA), cv2.resize(w_, sz, interpolation=cv2.INTER_AREA)))
    c_, w_ = lv[-1]; f_ = np.where((w_ > 1e-6)[..., None], c_ / np.maximum(w_, 1e-6)[..., None], 0)
    for c2, w2 in reversed(lv[:-1]):
        upf = cv2.resize(f_, (w2.shape[1], w2.shape[0]), interpolation=cv2.INTER_LINEAR); a_ = np.clip(w2 * 2, 0, 1)[..., None]; f_ = c2 / np.maximum(w2, 1e-6)[..., None] * a_ + upf * (1 - a_)
    return f_
rstat = []
if "--retex" in sys.argv:                                                                                  # 기본 꺼짐: 연구실에서 조명 둘레가 하얗게 얼룩지고 타일 줄이 겹쳐 보여 더 나빠졌다(사진이 몇 cm 어긋난 것이 화소 단위 이어 붙이기에선 그대로 드러남)
    t4 = time.time(); RW, RH = 1280, 960; RFX, RFY, RCX, RCY = np.array(KW[2:]) * (RW / KW[0]); fidx = {j: i for i, j in enumerate(used_f)}
    shm = float(np.median(list(SHP.values()))); SHN = {j: float(np.clip(v_ / shm, 0.3, 1.5)) for j, v_ in SHP.items()}
    cand = {}
    for k, (th, tw), gs, (Gh, Gw), (jj, ii), sl in SHEETS:
        if res["sheets"][k].get("kind", "") in ("photobake_ceiling",): continue
        mk_ = (si >= sl.start) & (si < sl.stop); cf_ = np.bincount(fi[mk_], minlength=NF_); fs_ = [used_f[i] for i in np.flatnonzero(cf_ >= 10)]
        if fs_: cand[k] = fs_
    needf = sorted({j for fs_ in cand.values() for j in fs_}); BIG, DEPC = {}, {}
    for c0 in range(0, len(needf), 60):
        ch_ = needf[c0:c0 + 60]; fr = vtc.read_frames_exact(cam["video"], [rows[j] + views.VSHIFT for j in ch_])
        for j in ch_:
            im_ = fr.get(int(rows[j]) + views.VSHIFT)
            if im_ is not None: BIG[j] = cv2.resize(im_, (RW, RH), interpolation=cv2.INTER_AREA)
        del fr
    print(f"다시 굽기: 판 {len(cand)}장 · 프레임 {len(BIG)}장 {RW}×{RH} 꺼냄 ({time.time() - t4:.0f}초)", flush=True)
    def depthj(j):
        if j not in DEPC: DEPC[j] = vtc.read_depth(cam["depth"][j])
        return DEPC[j]
    def look(j, Q, nrm, big):
        """자리 Q (N,3) 를 프레임 j 에 비춤 → (보임, 화질 무게, 기준 카메라로 맞춘 log 선형 색 (N,3))"""
        c = T[j][:3, 3]; R = T[j][:3, :3]; Xc = (Q - c) @ R; z = Xc[:, 2]; ok = z > 0.3
        W_, H_, fx_, fy_, cx_, cy_ = (RW, RH, RFX, RFY, RCX, RCY) if big else (SW, SH, FX, FY, CX, CY)
        zz = np.maximum(z, 1e-3); u = fx_ * Xc[:, 0] / zz + cx_; v = fy_ * Xc[:, 1] / zz + cy_; ok &= (u > 0.03 * W_) & (u < 0.97 * W_) & (v > 0.03 * H_) & (v < 0.97 * H_)
        d = Q - c; L = np.linalg.norm(d, axis=1); cosv = np.abs(d @ nrm) / np.maximum(L, 1e-6); ok &= (L < 5.0) & (cosv > 0.25)
        D = depthj(j); sd = D.shape[1] / W_; dd = D[np.clip((v * sd).astype(int), 0, D.shape[0] - 1), np.clip((u * sd).astype(int), 0, D.shape[1] - 1)]
        ok &= (dd > 0.2) & (np.abs(dd - z) < 0.04 + 0.015 * z)
        wq = (cosv ** 2 / np.maximum(L, 0.7) ** 2 * np.clip(np.minimum.reduce([u, v, W_ - u, H_ - v]) / (0.08 * W_), 0.2, 1) * SHN.get(j, 1.0)).astype(np.float32)
        col = np.zeros((len(Q), 3), np.float32); io = np.flatnonzero(ok); img = BIG[j] if big else SMALL[j]
        for c1 in range(0, len(io), 30000):
            ic = io[c1:c1 + 30000]; col[ic] = cv2.remap(img, u[ic].astype(np.float32)[:, None], v[ic].astype(np.float32)[:, None], cv2.INTER_LINEAR)[:, 0]
        ok &= col.max(1) < 245; wq[~ok] = 0; lg = np.zeros((len(Q), 3), np.float32)                     # 하얗게 날아간 화소(조명)는 쓰지 않음
        if ok.any(): lg[ok] = calib(np.log(lin(col[ok] / 255.0) + 1e-3), np.full(int(ok.sum()), fidx[j]))
        return ok, wq, lg
    def affine(V, F, UV):
        fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); ar = np.linalg.norm(fn, axis=1); n0 = fn[np.argmax(ar)] / max(ar.max(), 1e-12)
        if not np.all(np.abs((V - V[F[0, 0]]) @ n0) < 0.01): return None
        e1 = np.cross(n0, [0, 0, 1.0]) if abs(n0[2]) < 0.9 else np.cross(n0, [1.0, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n0, e1)
        X2 = np.c_[V @ e1, V @ e2]; A_ = np.c_[X2, np.ones(len(V))]; M = np.linalg.lstsq(A_, UV, rcond=None)[0]
        return (n0, e1, e2, float(np.median(V @ n0)), M) if np.abs(A_ @ M - UV).max() < 0.005 else None
    LP = float(opt("potts", 0.6))
    for k, (th, tw), gs, (Gh, Gw), (jj, ii), sl in SHEETS:
        if k not in cand: continue
        d = np.load(os.path.join(src, f"sheet_{k:03d}.npz")); V, F, UV = d["v"].astype(np.float64), d["f"], d["uv"].astype(np.float64); af = affine(V, F, UV)
        if af is None: continue
        n0, e1, e2, d0, M = af; Mi = np.linalg.inv(M[:2]); fs = cand[k]; NFs = len(fs); t5 = time.time()
        def t2w(px, py):
            x2 = (np.c_[(px + 0.5) / tw, 1 - (py + 0.5) / th] - M[2]) @ Mi; return x2[:, :1] * e1 + x2[:, 1:] * e2 + d0 * n0
        cov = np.zeros((th, tw), np.uint8); cv2.fillPoly(cov, list(np.round(np.c_[UV[:, 0] * tw, (1 - UV[:, 1]) * th] * 16).astype(np.int32)[F]), 1, shift=4); cov = cv2.dilate(cov, np.ones((5, 5), np.uint8)) > 0
        ts_ = float(np.linalg.norm(Mi[0]) / tw); bs = max(2, int(round(0.08 / ts_))); nbx, nby = -(-tw // bs), -(-th // bs)
        cb = np.zeros((nby * bs, nbx * bs), bool); cb[:th, :tw] = cov; cb = cb.reshape(nby, bs, nbx, bs).any((1, 3)); by_, bx_ = np.nonzero(cb)
        Qb = t2w(np.minimum((bx_ + 0.5) * bs, tw - 1), np.minimum((by_ + 0.5) * bs, th - 1)); S = np.zeros((NFs, len(by_)), np.float32); Lb = np.zeros((NFs, len(by_)), np.float32)
        for a_, j in enumerate(fs): ok_, wq_, lg_ = look(j, Qb, n0, False); S[a_] = wq_; Lb[a_] = lg_.mean(1)
        vis = S > 0; nv = vis.sum(0)
        if nv.max() == 0: continue
        med = np.nanmedian(np.where(vis, Lb, np.nan), 0) if (nv >= 3).any() else np.zeros(len(by_)); S[vis & (nv >= 3)[None] & (np.abs(Lb - med[None]) > 0.15)] = 0     # 다른 사진들과 다른 사진은 그 칸에서 뺌
        CG = np.full((NFs, nby, nbx), np.inf, np.float32); sm_ = S.max(0); CG[:, by_, bx_] = np.where(S > 0, -np.log(S / np.maximum(sm_, 1e-12)[None] + 1e-4), np.inf)
        lab = np.full((nby, nbx), -1, np.int32); okb = np.isfinite(CG).any(0); lab[okb] = np.argmin(CG, 0)[okb]
        for it in range(5):                                                                               # 이웃 칸과 같은 사진을 좋아하게(Potts, ICM)
            pad = np.pad(lab, 1, constant_values=-1); nb = [pad[:-2, 1:-1], pad[2:, 1:-1], pad[1:-1, :-2], pad[1:-1, 2:]]; nn_ = sum((x_ >= 0).astype(np.float32) for x_ in nb)
            tot = np.stack([CG[a_] + LP * (nn_ - sum((x_ == a_).astype(np.float32) for x_ in nb)) for a_ in range(NFs)]); new = np.argmin(tot, 0); lab = np.where(okb, new, -1).astype(np.int32)
        OUT = np.zeros((th, tw, 3), np.float32); HAS = np.zeros((th, tw), bool); FC = np.zeros((th, tw, 3), np.float32); FN = np.zeros((th, tw), np.float32); TS = 256
        for ty in range(0, th, TS):
            for tx in range(0, tw, TS):
                ya, yb, xa, xb = max(ty - 1, 0), min(ty + TS + 1, th), max(tx - 1, 0), min(tx + TS + 1, tw)
                if not cov[ya:yb, xa:xb].any(): continue
                hh, ww_ = yb - ya, xb - xa; pyy, pxx = np.mgrid[ya:yb, xa:xb]; Q = t2w(pxx.ravel(), pyy.ravel()); bl = lab[np.minimum(pyy // bs, nby - 1), np.minimum(pxx // bs, nbx - 1)].ravel()
                lb_t = lab[ya // bs:(yb - 1) // bs + 1, xa // bs:(xb - 1) // bs + 1]; Sg = np.zeros((NFs, nby, nbx), np.float32); 
                ft = set(np.unique(lb_t[lb_t >= 0]).tolist()); sc_t = np.zeros(NFs)
                inb = (by_ >= ya // bs) & (by_ <= (yb - 1) // bs) & (bx_ >= xa // bs) & (bx_ <= (xb - 1) // bs); sc_t = S[:, inb].sum(1)
                ft |= set(np.argsort(-sc_t)[:4][sc_t[np.argsort(-sc_t)[:4]] > 0].tolist()); ft = sorted(ft)
                if not ft: continue
                OK = np.zeros((len(ft), len(Q)), bool); WQ = np.zeros((len(ft), len(Q)), np.float32); LGt = np.zeros((len(ft), len(Q), 3), np.float32)
                for a_, fa in enumerate(ft): OK[a_], WQ[a_], LGt[a_] = look(fs[fa], Q, n0, True)
                lt = LGt.mean(2); nvt = OK.sum(0)
                if (nvt >= 3).any():
                    mt = np.nanmedian(np.where(OK, lt, np.nan)[:, nvt >= 3], 0); bad = np.zeros_like(OK); bad[:, nvt >= 3] = OK[:, nvt >= 3] & (np.abs(lt[:, nvt >= 3] - mt[None]) > 0.2); OK &= ~bad   # 텍셀마다도(가는 의자 다리)
                pos = np.full(len(Q), -1); fmap = {fa: a_ for a_, fa in enumerate(ft)}; hasb = bl >= 0; pos[hasb] = np.array([fmap.get(x_, -1) for x_ in bl[hasb]])
                good = (pos >= 0) & OK[np.maximum(pos, 0), np.arange(len(Q))]; alt = np.argmax(np.where(OK, WQ, -1), 0); pos = np.where(good, pos, np.where(OK.any(0), alt, -1))
                L2 = pos.reshape(hh, ww_); val = np.where((pos >= 0)[:, None], LGt[np.maximum(pos, 0), np.arange(len(Q))], 0).reshape(hh, ww_, 3); OKr = OK.reshape(len(ft), hh, ww_); LGr = LGt.reshape(len(ft), hh, ww_, 3)
                cy0, cy1, cx0, cx1 = ty - ya, min(ty + TS, th) - ya, tx - xa, min(tx + TS, tw) - xa
                for dy, dx in ((0, 1), (1, 0)):                                                           # 사진이 바뀌는 이음매: 두 사진 색 차이를 반씩
                    A_ = L2[:hh - dy, :ww_ - dx]; B_ = L2[dy:, dx:]; sm2 = (A_ >= 0) & (B_ >= 0) & (A_ != B_)
                    if not sm2.any(): continue
                    yy, xx = np.nonzero(sm2); a1, b1 = A_[yy, xx], B_[yy, xx]; y2, x2_ = yy + dy, xx + dx
                    okp = OKr[b1, yy, xx] & OKr[a1, y2, x2_]
                    yy, xx, a1, b1, y2, x2_ = yy[okp], xx[okp], a1[okp], b1[okp], y2[okp], x2_[okp]
                    dlt = 0.5 * ((LGr[a1, yy, xx] - LGr[b1, yy, xx]) + (LGr[a1, y2, x2_] - LGr[b1, y2, x2_]))
                    for (py_, px_, sg) in ((yy, xx, -0.5), (y2, x2_, 0.5)):
                        inn = (py_ >= cy0) & (py_ < cy1) & (px_ >= cx0) & (px_ < cx1)
                        np.add.at(FC, (py_[inn] + ya, px_[inn] + xa), sg * dlt[inn]); np.add.at(FN, (py_[inn] + ya, px_[inn] + xa), 1)
                core = (slice(ty, min(ty + TS, th)), slice(tx, min(tx + TS, tw))); cs_ = (slice(cy0, cy1), slice(cx0, cx1))
                OUT[core] = val[cs_]; HAS[core] = (L2[cs_] >= 0) & cov[core]
        if not HAS.any(): continue
        kn = FN > 0
        if kn.any(): OUT += np.clip(pushpull_f(FC / np.maximum(FN, 1)[..., None], kn), -0.5, 0.5)
        pth = os.path.join(out, f"sheet_{k:03d}"); old = lin(cv2.imread(pth + ".jpg")[:, :, ::-1].astype(np.float32) / 255)
        al = np.clip(cv2.distanceTransform(HAS.astype(np.uint8), cv2.DIST_L2, 3) / 6.0, 0, 1)[..., None]       # 못 본 곳과의 경계는 6 텍셀에 걸쳐 섞음
        newt = srgb(np.exp(OUT) * al + old * (1 - al)); cv2.imwrite(pth + ".jpg", (newt[:, :, ::-1] * 255 + 0.5).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 92])
        rstat.append(dict(sheet=k, kind=res["sheets"][k].get("kind"), frames=NFs, retex=round(float(HAS[cov].mean()), 2), patches=int(len(np.unique(lab[lab >= 0]))), seam_px=int(kn.sum()), s=round(time.time() - t5, 1)))
    print(f"다시 굽기 끝: 판 {len(rstat)}장 · 텍셀 가운데 다시 구운 비율 {np.mean([r_['retex'] for r_ in rstat]) if rstat else 0:.2f} · {time.time() - t4:.0f}초", flush=True)

# 정점 색 메쉬: 5 cm 칸마다 (맞춘 색 합 · 지금 색 합) → 12 cm 둘레(가우스 6 cm)로 모은 비율
VX = 0.05; vs = [s_ for s_ in vslices if s_ is not None]; vidx = np.concatenate([np.arange(s_[1].start, s_[1].stop) for s_ in vs]) if vs else np.zeros(0, int)
key = np.floor(P[vidx] / VX).astype(np.int64); ukey, kinv = np.unique(key, axis=0, return_inverse=True); kinv = kinv.ravel(); nv_ = len(ukey)
mv = okv[vidx].astype(np.float64) * np.clip(wsum[vidx] / max(np.median(wsum[okv]), 1e-12), 0.2, 1.0)
ST = np.stack([np.bincount(kinv, mv * TGT[vidx, c], nv_) for c in range(3)], 1); SL = np.stack([np.bincount(kinv, mv * CUR[vidx, c], nv_) for c in range(3)], 1); SM = np.bincount(kinv, mv, nv_)
ctr = (ukey + 0.5) * VX; tree = cKDTree(ctr); Dm = tree.sparse_distance_matrix(tree, 0.12, output_type="coo_matrix")
Wm = sparse.coo_matrix((np.exp(-Dm.data ** 2 / (2 * 0.06 ** 2)), (Dm.row, Dm.col)), shape=(nv_, nv_)).tocsr() + sparse.identity(nv_, format="csr")
st_, sl_, sm_ = Wm @ ST, Wm @ SL, Wm @ SM; have = sm_ > 0.3; lrv = np.where(have[:, None], np.log((st_ + 1e-4) / (sl_ + 1e-4)), np.nan)
if have.any() and not have.all():
    hv = np.flatnonzero(have); dd, nn = cKDTree(ctr[hv]).query(ctr[~have], k=1, distance_upper_bound=0.5); okn = np.isfinite(dd)
    tmp = np.full((int((~have).sum()), 3), np.log(gratio)); tmp[okn] = lrv[hv[nn[okn]]]; lrv[~have] = tmp
if not have.any(): lrv = np.tile(np.log(gratio), (nv_, 1))
Yv = lrv.mean(1, keepdims=True); lrv = np.clip(Yv, LG - LIM, LG + LIM) + np.clip(lrv - Yv, -0.06, 0.06); vtree = cKDTree(ctr)        # 정점도 색 비율은 ±6 % 만
def vratio(X):
    kk = np.floor(X / VX).astype(np.int64); dd, nn = vtree.query((kk + 0.5) * VX, k=1, distance_upper_bound=0.5); r_ = np.tile(np.log(gratio), (len(X), 1)); okq = np.isfinite(dd); r_[okq] = lrv[nn[okq]]; return np.exp(r_)
C_new = srgb(lin(C0) * vratio(Vp)); np.save(os.path.join(out, "visual_colors.npy"), C_new.astype(np.float32))
for name, V, F, C in MESHES[1:]:
    e = dict(np.load(os.path.join(src, name + ".npz"))); e["c"] = srgb(lin(e["c"]) * vratio(e["v"])); np.savez(os.path.join(out, name + ".npz"), **e)
bp = os.path.join(src, "backdrop.npz")
if os.path.exists(bp): b = dict(np.load(bp)); b["c"] = srgb(lin(b["c"]) * vratio(b["v"])); np.savez(os.path.join(out, "backdrop.npz"), **b)
res["color_match"] = dict(frames=NF_, samples=int(NS), seen=round(float(seen.mean()), 2), spread_before=round(s_before, 4), spread_after=round(s_after, 4), room_ratio=np.round(gratio, 3).tolist(),
                          frame_gain_p5_p95=np.round(np.percentile(gl, [5, 95]), 3).tolist(), sheets=stat, retex=rstat, sheets_skipped=skipped, s=round(time.time() - t0, 1))
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
print(f"판 {len(stat)}장 · 정점 색 메쉬 {len(MESHES)}개 다시 칠함 · {time.time() - t0:.0f}초", flush=True)
