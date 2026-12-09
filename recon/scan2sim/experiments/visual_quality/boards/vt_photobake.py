"""영상 프레임 몇 장으로 판에 사진 굽기 — 천장(평면을 바닥 범위까지 늘림) · 책상 옆판 · 가림판.
python vt_photobake.py <작업> <vt 출력(바탕)> <새 출력> [--px=0.01] [--nf=6] [--ceil=auto|keep|replace] [--no-ceiling] [--no-panels] [--join]
--join: 판끼리 만나는 선까지 띠를 늘이고 사진을 구움(junction_strips.py). 천장을 바꾸는 판이 먼저 있어야 하므로 천장 굽기를 한 출력 위에서 --no-ceiling --no-panels --join 으로 따로 돌림.
사용자: "판떼기가 너무 인위적 · 단색 · 질감이 없다" → 원인 = 그 판들은 엔진 메쉬 색(수백 장 평균이라 뭉개짐)이나 한 색으로 칠했음.
"기존에 있는 고해상도 영상의 프레임 몇 장으로 사진을 구우면 안 되나" → 이 단계.
 굽기(판 하나 = 직사각형, 가로 u · 세로 v 축): 판 가운데를 정면에 가깝게 · 가까이 · 선명하게 본 키프레임을 점수로 골라 nf 장. 텍셀(px)마다 그 프레임들에 비춰
   보이는지(화면 안 · 그 프레임의 LiDAR 깊이가 텍셀보다 4 cm 넘게 앞이면 가림) · 무게(정면도² / 거리² × 선명도).
   밝기 · 색 배율은 쓰는 사진 모두를 한꺼번에 풂(겹쳐 본 텍셀의 로그 비율 → 최소제곱; 먼저 판 전체를 성기게 봐서 풂).
   천장은 무게를 칸 단위로 흐려 경계 없이 섞고, 판은 3장 넘게 본 텍셀의 가운데값(케이블 빼기). 어느 프레임에도 안 보인 텍셀은 둘레 색으로 채움(cv2.inpaint).
   큰 판은 512 텍셀 칸으로 나눠 구움(복도 천장 21.8 × 78.1 m 를 한 번에 하면 사진 151 장 × 텍셀 470 만 = 메모리 8 GB).
 천장: 위를 보는(아래를 향한) 판 가운데 가장 넓은 층의 높이 · 바닥 판이 덮은 범위(2 cm 칸으로 그려 구멍 메움) ∪ 같은 층 원래 천장 판 − 다른 천장 층 → 그 범위에 판을 세우고 굽기.
   두 방식(--ceil=auto 가 고름):
   · keep — 같은 층 원래 천장 판이 범위의 60 % 넘게 덮으면 원래 판은 그대로 두고 빈 곳만 구운 판으로 메움. 구운 색은 원래 판과 겹쳐 본 텍셀의 비율로
     맞춤(경계 근처는 그 자리 비율, 먼 곳은 전체 가운데값). 구운 판은 원래 판보다 4 mm 위에 두고 4 cm 겹침(아래에서 보면 원래 판이 앞).
     (연구실: 천장을 덜 비춰 찍어 쓸 사진이 16 장뿐 — 통째로 바꿨더니 원래 판보다 번지고 조명이 두 겹으로 찍혔다)
   · replace — 덜 덮으면(강의실 · 복도) 같은 층 원래 판을 비우고 새 판 하나로 통째로 바꿈(겹쳐 두면 두 판이 몇 mm 어긋나 조명 둘레에 이음매가 보였다).
   천장 가림 판정(매달린 프로젝터가 천장에 길게 늘어난 유령으로 찍혔다): ⓪ 깊이 모델 — 사진마다 상대 깊이를 '천장 면이라면 이 깊이'에 맞춰 면보다 7 % 넘게 가까운 화소를
   가림으로(front_masks; 프로젝터는 엔진 메쉬에 거의 없고 멀어서 LiDAR 깊이도 없었다 — 이것만 효과가 있었음). 맞추기에 실패한 사진(천장이 화면에 조금)은 천장에 안 씀.
   keep 의 빈 곳은 사진이 본 곳(+10 cm)만 메우고, 아무도 안 본 넓은 곳은 원래 면을 그대로 둠. ① 카메라에서 텍셀까지 광선이 엔진 메쉬(천장 8 cm 아래까지 — 프로젝터 · 벽 · 가구)에
   6 cm 넘게 앞에서 맞으면 가림(Open3D 광선; 먼 프로젝터는 LiDAR 가 잘 못 봄) ② LiDAR 깊이의 가까운 물체 테두리를 2 칸 넓힘(여유 = 거리의 3.5 %).
   정면도 0.1 아래(아주 비스듬히 본) 사진은 천장에 안 씀(0.35 로 하면 높은 강의실 천장은 80 % 가 빠졌다). 같은 자리에서 다른 사진과 밝기가 크게 다른 사진은 뺌(메쉬에 없는 프로젝터 유령). 안 보인 텍셀은 반씩 줄인 단계로 둘레 색을 부드럽게 메움(cv2.inpaint 는 넓은 구멍에 줄무늬).
   새 판이 덮는 곳의 천장 12 cm 안 울퉁불퉁한 원래 면은 지움(12 cm 넘게 내려온 프로젝터 · 에어컨은 남김). 판 메쉬는 5 cm 네모 칸(1 cm 텍셀 하나마다 네모를 두면 삼각형이 수백만 개).
 책상 옆판 · 가림판: result.json 의 desk_panels · partitions 자리에서 양쪽 큰 면에 2 mm 앞으로 사진 판을 덧댐(스캔 색 판 위를 덮음).
결과: 새 판은 sheet_NNN.npz(v · f · uv) + .jpg, result.json["photobake"]."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes"))
import numpy as np, cv2, vtc, vt, views
from scipy import ndimage as ndi
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
PX, NF, CEIL = float(opt("px", 0.01)), int(opt("nf", 6)), opt("ceil", "auto"); t0 = time.time(); up = np.array([0, 0, 1.0])
cam = vtc.cameras(job); rows = np.asarray(cam["row"]).astype(int); T = cam["T"]; KW = cam["K"]; s16 = 1920.0 / KW[0]; FX, FY, CX, CY = (np.array(KW[2:]) * s16)
G = vtc.read_prims(vtc.usd_path(job)); res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); drop = np.load(os.path.join(src, "visual_drop.npy"))
fl = [s for s in res["sheets"] if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]; zf = float(fl[0]["d"]) if fl else float(np.percentile(G["Visual"][0][:, 2], 1))
CP = T[:, :3, 3]; FW = T[:, :3, 2]


def rect_points(o, u, v, W, H, px):
    nu, nv = max(int(np.ceil(W / px)), 2), max(int(np.ceil(H / px)), 2); su, sv = W / nu, H / nv
    ii, jj = np.meshgrid(np.arange(nu), np.arange(nv)); P = o + u * ((ii + 0.5) * su)[..., None] + v * ((nv - 1 - jj + 0.5) * sv)[..., None]       # 그림 줄 0 = 위(v 큰 쪽)
    return P, nu, nv


def choose(center, n, k=NF, dmax=5.0):
    d = center - CP; L = np.linalg.norm(d, axis=1); cosv = np.maximum(-(d @ n) / np.maximum(L, 1e-6), 0); look = (d * FW).sum(1) / np.maximum(L, 1e-6)
    sc = cosv ** 2 * np.clip(look, 0, 1) ** 2 / np.maximum(L, 0.5) ** 2 * (L < dmax); order = np.argsort(-sc); pick = []
    for j in order:
        if sc[j] <= 0: break
        if all(abs(int(rows[j]) - int(rows[q])) > 40 for q in pick): pick.append(int(j))
        if len(pick) >= k: break
    return pick


SHARP, DEP, RAY, FRONT, SHIFT, JC = {}, {}, {}, {}, {}, {}
def load_yolo(job, groups=("person",), grow=2):
    """yolo_masks.py 가 만든 키프레임별 마스크(192 × 256) → {키프레임 번호: 마스크}. 테두리를 grow 칸(≈ 15 화소) 넓힘(깊이 · 색 사진의 몇 cm 어긋남 · 머리카락)"""
    p = os.path.join(job, "yolo_masks.npz")
    if not os.path.exists(p): print("  --yolo: yolo_masks.npz 없음 — 빼지 않음", flush=True); return {}
    d = np.load(p); m = np.zeros((len(d["j"]), 192, 256), bool); k = np.ones((2 * grow + 1, 2 * grow + 1), np.uint8)
    for g in groups: m |= np.unpackbits(d[g], axis=-1)[..., :256].astype(bool)
    return {int(j): cv2.dilate(mi.astype(np.uint8), k) > 0 for j, mi in zip(d["j"], m) if mi.any()}
YM = load_yolo(job) if "--yolo" in sys.argv else {}                                                    # --yolo: YOLO 가 사람이라 본 화소는 굽지 않음(사람 색 · 테두리 번짐)
def footprint(j, zs, nv, nu, bx0, by0, su, sv, dmax=7.5):
    """사진 j 가 천장 면(높이 zs)에서 보는 범위의 격자 상자 (r0, r1, c0, c1) 또는 None — 화면 둘레 광선을 면에 맞히고 카메라 둘레 dmax 안으로 자름"""
    e = np.linspace(0, 1, 16); bu = np.r_[e * 1919, np.full(16, 1919), e[::-1] * 1919, np.zeros(16)]; bv = np.r_[np.zeros(16), e * 1439, np.full(16, 1439), e[::-1] * 1439]
    d = np.c_[(bu - CX) / FX, (bv - CY) / FY, np.ones(64)] @ T[j][:3, :3].T; c = T[j][:3, 3]; t = np.where(d[:, 2] > 1e-3, (zs - c[2]) / np.maximum(d[:, 2], 1e-3), 1e9)
    p = c[:2] + d[:, :2] * t[:, None]; off = p - c[:2]; L = np.linalg.norm(off, axis=1); p = c[:2] + off * np.minimum(1, dmax / np.maximum(L, 1e-6))[:, None]
    p = np.vstack([p, c[:2]]); cc = (p[:, 0] - bx0) / su; rr = (p[:, 1] - by0) / sv
    r0, r1, c0, c1 = max(int(rr.min()) - 2, 0), min(int(rr.max()) + 3, nv), max(int(cc.min()) - 2, 0), min(int(cc.max()) + 3, nu)
    return (r0, r1, c0, c1) if r1 - r0 > 20 and c1 - c0 > 20 else None


def align_frames(P, n, picks, mask, gain, geo):
    """A. 사진 맞추기(천장): 사진마다 천장 면에 펼친 그림을 지금까지 쌓은 모자이크에 맞춤(밝기 기울기 그림끼리 ECC, 평면 위 이동 + 회전).
    자세가 2~5 cm 어긋나 섞으면 조명 테두리가 두 겹 · 번짐이 됐다. 무게가 큰 사진부터, 겹침이 적은 사진은 한 번 더 미뤘다가. 10 cm · 3° 넘게 고치려 하면 버림(잘못 맞춤)."""
    nv, nu = P.shape[:2]; bx0, by0, su, sv = geo; mos = np.zeros((nv, nu), np.float32); den = np.zeros((nv, nu), np.float32); IM = {}
    for j in picks:
        img = frame_of(j); fb = footprint(j, P[0, 0, 2], nv, nu, bx0, by0, su, sv) if img is not None else None
        if fb is None: continue
        r0, r1, c0, c1 = fb; Qc = P[r0:r1, c0:c1].reshape(-1, 3); r = sample(Qc, n, j, img, mask[r0:r1, c0:c1].ravel(), True)
        if r is None: continue
        g = (r[0] * gain.get(j, np.ones(3, np.float32))[None]).mean(1).reshape(r1 - r0, c1 - c0); w = r[1].reshape(r1 - r0, c1 - c0); IM[j] = (fb, g, w)
    grad = lambda a: cv2.GaussianBlur(np.hypot(cv2.Sobel(a, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(a, cv2.CV_32F, 0, 1, ksize=3)), (0, 0), 1.5)
    order = sorted(IM, key=lambda j: -float(IM[j][2].sum())); done = 0; tried = set(); queue = list(order); nok = 0; why = dict(small=0, ecc=0, far=0)
    while queue:
        j = queue.pop(0); (r0, r1, c0, c1), g, w = IM[j]; vj = w > 0; mc = den[r0:r1, c0:c1] > 0; ov = vj & mc; Wm = np.eye(2, 3, dtype=np.float32); good = done == 0
        if done > 0:
            if ov.sum() < 1500:
                if j not in tried: tried.add(j); queue.append(j); continue
                why["small"] += 1
            else:
                ref = mos[r0:r1, c0:c1] / np.maximum(den[r0:r1, c0:c1], 1e-9)
                try:
                    _, Wm = cv2.findTransformECC(grad(ref), grad(np.where(vj, g, ref).astype(np.float32)), Wm, cv2.MOTION_EUCLIDEAN, (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 60, 1e-4), cv2.erode(ov.astype(np.uint8), np.ones((5, 5), np.uint8)), 5)
                    tx, ty = Wm[0, 2] * su, Wm[1, 2] * sv; th = np.degrees(np.arctan2(Wm[1, 0], Wm[0, 0])); good = np.hypot(tx, ty) < 0.10 and abs(th) < 3
                    why["far"] += not good
                except cv2.error: good = False; why["ecc"] += 1
                if not good: Wm = np.eye(2, 3, dtype=np.float32)
        if good and done > 0:                                                                         # 격자 → 세계 xy 로: 이 사진에서 x 자리는 W(x) 에서 읽어야 함
            Gm = np.array([[1 / su, 0, -bx0 / su - 0.5 - c0], [0, 1 / sv, -by0 / sv - 0.5 - r0], [0, 0, 1]]); M = np.linalg.inv(Gm) @ np.vstack([Wm, [0, 0, 1]]) @ Gm; SHIFT[j] = M; nok += 1
        gw = cv2.warpAffine(g, Wm, (c1 - c0, r1 - r0), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP); ww = cv2.warpAffine(w, Wm, (c1 - c0, r1 - r0), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        mos[r0:r1, c0:c1] += gw * ww ** 4; den[r0:r1, c0:c1] += ww ** 4; done += 1
    sh = [np.hypot(*(M[:2, 2] + (M[:2, :2] - np.eye(2)) @ np.array([bx0 + nu * su / 2, by0 + nv * sv / 2]))) for M in SHIFT.values()]
    print(f"  사진 맞추기: {nok}/{len(IM)}장 고침 (겹침 적음 {why['small']} · 수렴 못 함 {why['ecc']} · 너무 멀어 버림 {why['far']}) (고친 거리 가운데 {100 * np.median(sh) if sh else 0:.1f} cm)", flush=True)
def front_masks(picks, zc):
    """천장 앞을 가린 것 찾기(깊이 모델): 사진마다 깊이 모델(Depth Anything V2 작은 판)의 상대 역깊이를 '천장 면이라면 이 화소의 깊이'에 맞추고(위로 15° 넘게 본 화소로,
    튀는 것 빼며 4번), 면보다 7 % 넘게 가까운 화소 = 천장 앞의 물체 → FRONT[j]. 엔진 메쉬에 없는 프로젝터 · 멀어서 LiDAR 깊이가 없는 곳도 잡음."""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learned_depth")); import ld_common as LD
    try: dev, cm = LD.compile_models(("GPU", "NPU", "CPU"))[0]
    except Exception as e: print(f"  깊이 모델 못 씀({e}) — 건너뜀", flush=True); return
    hh, ww = LD.H, LD.W; uu, vv = np.meshgrid((np.arange(ww) + 0.5) * 1920 / ww, (np.arange(hh) + 0.5) * 1440 / hh); dc = np.stack([(uu - CX) / FX, (vv - CY) / FY, np.ones_like(uu)], -1); nd = np.linalg.norm(dc, axis=-1); n_ = 0
    for j in picks:
        img = frame_of(j)
        if img is None: continue
        dzw = dc @ T[j][2, :3]; t = np.where(dzw > 1e-3, (zc - T[j][2, 3]) / np.maximum(dzw, 1e-3), np.nan); valid = np.isfinite(t) & (t > 0.3) & (t < 15)
        fit = valid & (dzw / nd > np.sin(np.radians(15)))
        if fit.sum() < 3000: continue
        pred = np.asarray(cm(LD.prep(img))[0]).squeeze().astype(np.float32); x = pred[fit].astype(np.float64); y = 1.0 / t[fit]; keep = np.ones(len(x), bool); a = 0.0
        for _ in range(4):
            if keep.sum() < 1000: break
            a, b = np.linalg.lstsq(np.c_[x[keep], np.ones(keep.sum())], y[keep], rcond=None)[0]; r = (a * x + b) / y - 1; keep = np.abs(r) < max(0.03, 2.5 * np.median(np.abs(r[keep])))
        if a <= 0 or keep.mean() < 0.4: continue                                                       # 맞추기 실패(천장이 화면의 적은 부분)
        FRONT[j] = cv2.dilate((valid & ((a * pred + b) * np.nan_to_num(t) > 1.07)).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0; n_ += 1
        if os.environ.get("S2S_PB_DEBUG"):                                                             # 확인용 그림: 빨강 = 천장 앞 물체, 파랑 = 천장 면으로 맞춘 화소
            sm = cv2.resize(img, (ww, hh)).copy(); sm[FRONT[j]] = (0.5 * sm[FRONT[j]] + [127, 0, 0]).astype(np.uint8); fk = np.zeros_like(fit); fk[fit] = keep; sm[fk] = (0.6 * sm[fk] + [0, 0, 100]).astype(np.uint8)
            cv2.imwrite(os.path.join(os.environ["S2S_PB_DEBUG"], f"front_{j:04d}.jpg"), sm[:, :, ::-1])
    print(f"  깊이 모델({dev})로 천장 앞 물체 찾음: 사진 {n_}/{len(picks)}장", flush=True)
def ray_scene(zc):
    """천장 가림 판정용 광선 장면: 천장 8 cm 아래까지의 엔진 메쉬(매달린 프로젝터 · 에어컨 · 벽 · 가구). 천장 자신의 울퉁불퉁한 면은 뺌."""
    import open3d as o3d
    V, F = G["Visual"][0], G["Visual"][1]; keep = V[F].mean(1)[:, 2] < zc - 0.08; s = o3d.t.geometry.RaycastingScene()
    s.add_triangles(o3d.core.Tensor(np.ascontiguousarray(V, np.float32)), o3d.core.Tensor(np.ascontiguousarray(F[keep], np.uint32))); RAY.update(scene=s, o3d=o3d)
def sharp(img):
    g = cv2.cvtColor(cv2.resize(img, (480, 360)), cv2.COLOR_RGB2GRAY); return float(cv2.Laplacian(g, cv2.CV_32F).var())


def depth(j, widen):
    if j not in DEP:
        D = vtc.read_depth(cam["depth"][j]).astype(np.float32); Dv = np.where(D > 0.2, D, 99.0).astype(np.float32)
        DEP[j] = (D, cv2.erode(Dv, np.ones((5, 5), np.uint8)))                                          # 둘째: 가까운 물체 테두리를 2 칸 넓힌 깊이(없는 깊이는 99 = 안 가림)
    return DEP[j][1 if widen else 0]


def sample(Q, n, j, img, mflat, widen):
    """텍셀 자리 Q (N, 3) 를 키프레임 j 에 비춤 → (색 (N, 3), 무게 (N,)) 또는 None — 안 보인 텍셀은 무게 0"""
    if widen and j in SHIFT: M = SHIFT[j]; Q = Q.copy(); Q[:, :2] = Q[:, :2] @ M[:2, :2].T + M[:2, 2]   # 천장: 이 사진의 자세 어긋남을 평면 위에서 바로잡은 자리에서 읽음(align_frames)
    R = T[j][:3, :3]; X = (Q - T[j][:3, 3]) @ R; z = X[:, 2]; ok = z > 0.2; u = np.full(len(Q), -1.0); v = np.full(len(Q), -1.0)
    u[ok] = FX * X[ok, 0] / z[ok] + CX; v[ok] = FY * X[ok, 1] / z[ok] + CY; ok &= (u > 2) & (v > 2) & (u < 1917) & (v < 1437)
    if mflat is not None: ok &= mflat
    dvec = Q - T[j][:3, 3]; L = np.linalg.norm(dvec, axis=1); cr = -(dvec @ n) / np.maximum(L, 1e-6); cosv = np.maximum(cr, 0.05)
    if widen: ok &= cr >= float(os.environ.get("S2S_PB_COS", "0.1"))                                                                          # 천장: 너무 비스듬히 본 사진은 안 씀(길게 늘어난 번짐)
    if ok.sum() < 50: return None
    D = depth(j, widen); sd = D.shape[1] / 1920.0; du, dv = np.clip((u * sd).astype(int), 0, D.shape[1] - 1), np.clip((v * sd).astype(int), 0, D.shape[0] - 1)
    dd = D[dv, du]; mg = np.maximum(0.04, 0.035 * z) if widen else 0.04; ok &= ~((dd > 0.2) & (dd < z - mg))       # 앞이 막힘
    if j in YM: ym = YM[j]; ok &= ~ym[np.clip((v * 192 / 1440).astype(int), 0, 191), np.clip((u * 256 / 1920).astype(int), 0, 255)]
    if widen and FRONT and j not in FRONT and os.environ.get("S2S_PB_STRICT", "1") == "1": return None   # 천장: 깊이 모델로 확인 못 한 사진은 안 씀(남은 프로젝터 얼룩)
    if widen and j in FRONT:                                                                           # 천장: 깊이 모델이 '천장 면보다 앞'이라 본 화소(프로젝터 · 벽)는 가림
        fm = FRONT[j]; ok &= ~fm[np.clip((v * fm.shape[0] / 1440).astype(int), 0, fm.shape[0] - 1), np.clip((u * fm.shape[1] / 1920).astype(int), 0, fm.shape[1] - 1)]
    if widen and os.environ.get("S2S_PB_CONFIRM", "0") == "1":                                         # 천장: LiDAR 가 그 자리를 천장으로 잰 사진만(깊이 없음 = 안 씀) — 멀리서 본 프로젝터는 LiDAR 깊이가 없어 가림 판정을 빠져나갔다
        d0 = depth(j, False)[dv, du]; ok &= (d0 > 0.2) & (np.abs(d0 - z) < np.maximum(0.08, 0.05 * z))
    if widen and RAY.get("scene") is not None and ok.any() and os.environ.get("S2S_PB_RAY", "1") == "1":                                            # 천장: 메쉬로도 가림 판정 — 카메라에서 텍셀까지 광선이 그 앞에서 메쉬(프로젝터 · 벽)에 맞으면 가림
        io = np.flatnonzero(ok); r_ = np.c_[np.repeat(T[j][:3, 3][None], len(io), 0), dvec[io] / L[io, None]].astype(np.float32)
        th = RAY["scene"].cast_rays(RAY["o3d"].core.Tensor(r_))["t_hit"].numpy(); ok[io[th < L[io] - 0.06]] = False
    if ok.sum() < 50: return None
    edge = np.minimum.reduce([u, v, 1919 - u, 1439 - v]) / 120.0
    w = (cosv ** 2 / np.maximum(L, 0.5) ** 2 * np.clip(edge, 0.1, 1) * SHARP.get(int(rows[j]), 1.0)).astype(np.float32); w[~ok] = 0
    col = np.zeros((len(Q), 3), np.float32); io = np.flatnonzero(ok)
    for c0 in range(0, len(io), 30000):                                                                 # cv2.remap 은 한 번에 32,767 줄까지
        ic = io[c0:c0 + 30000]; col[ic] = cv2.remap(img, u[ic].astype(np.float32)[:, None], v[ic].astype(np.float32)[:, None], cv2.INTER_LINEAR)[:, 0].astype(np.float32)
    return col, w


def frame_of(j): return frames.get(int(rows[j]) + views.VSHIFT)


def solve_gain(P, n, picks, mask, widen):
    """쓰는 사진 모두의 밝기 · 색 배율(색 채널마다)을 한꺼번에: 두 사진이 같이 본 텍셀의 로그 비율 가운데값 r_ij 로 g_i − g_j = r_ij 를 최소제곱, 평균 0.
    판 전체를 텍셀 25 만 개 안으로 성기게 봄(나눠 구워도 배율은 하나). (처음에는 '가장 좋은 사진' 하나에 맞춰 자리마다 쓰는 사진이 바뀌면 밝기가 튀었다)"""
    nv, nu = P.shape[:2]; s = max(1, int(np.ceil(np.sqrt(nv * nu / 250000)))); Ps = P[::s, ::s].reshape(-1, 3); ms = None if mask is None else mask[::s, ::s].ravel(); S = {}
    for j in picks:
        img = frame_of(j)
        if img is None: continue
        r = sample(Ps, n, j, img, ms, widen)
        if r is None: continue
        col, w = r; L = col.mean(1); ix = np.flatnonzero((w > 0) & (L > 25) & (L < 235)); S[j] = (ix, np.log(col[ix] + 1))
    ks = list(S); K = len(ks); rows_, rhs = [], []; need = max(30, 200 // (s * s))
    for p in range(K):
        for q in range(p + 1, K):
            i, j = ks[p], ks[q]
            if np.linalg.norm(CP[i] - CP[j]) > 12: continue
            _, ia, ib = np.intersect1d(S[i][0], S[j][0], assume_unique=True, return_indices=True)
            if len(ia) < need: continue
            row = np.zeros(K); row[p], row[q] = 1, -1; rows_.append(row); rhs.append(np.median(S[i][1][ia] - S[j][1][ib], 0))
    if not rows_: return {}
    sol = np.linalg.lstsq(np.vstack(rows_ + [np.ones(K) * 0.1]), np.vstack(rhs + [np.zeros(3)]), rcond=None)[0]
    return {k: np.exp(-sol[p]).astype(np.float32) for p, k in enumerate(ks)}


def bake(P, n, picks, mask, gain, smooth, widen):
    """P (nv, nu, 3) 텍셀 자리 → (색 float (nv, nu, 3), 본 텍셀 (nv, nu)). 512 텍셀 칸으로 나눠(천장은 흐림 때문에 둘레 24 텍셀 겹쳐) 구움."""
    nv, nu = P.shape[:2]; acc_img = np.zeros((nv, nu, 3), np.float32); seen = np.zeros((nv, nu), bool); TS, MG = 512, (24 if smooth else 0)
    for r0 in range(0, nv, TS):
        for c0 in range(0, nu, TS):
            r1, c1 = min(r0 + TS, nv), min(c0 + TS, nu)
            if mask is not None and not mask[r0:r1, c0:c1].any(): continue
            ra, rb, ca, cb = max(r0 - MG, 0), min(r1 + MG, nv), max(c0 - MG, 0), min(c1 + MG, nu); Pt = P[ra:rb, ca:cb]; th, tw = Pt.shape[:2]; Q = Pt.reshape(-1, 3)
            mt = None if mask is None else mask[ra:rb, ca:cb].ravel(); ctr = Q.mean(0); rad = np.linalg.norm(Pt[0, 0] - Pt[-1, -1]) / 2; A, Wt = [], []
            for j in picks:
                if np.linalg.norm(CP[j] - ctr) > 7.0 + rad: continue
                img = frame_of(j)
                if img is None: continue
                r = sample(Q, n, j, img, mt, widen)
                if r is not None: A.append(r[0] * gain.get(j, np.ones(3, np.float32))[None]); Wt.append(r[1])
            if not A: continue
            A, Wt = np.stack(A), np.stack(Wt)
            if smooth:                                                                                  # 천장: 무게를 칸 단위로 흐려 사진이 바뀌는 자리를 서서히, 좋은 사진 쪽으로 기울게 무게²
                # 튀는 색 빼기: 매달린 물체(엔진 메쉬에 없는 프로젝터 등)는 사진마다 천장의 다른 자리에 찍힘 → 한 자리에서 다른 사진들과 밝기가 크게 다른 사진은 뺌
                #   (3장 넘게 본 텍셀은 가운데값에서 15 % + 12 넘게 먼 것, 2장만 본 텍셀은 어두운 쪽 — 천장은 흰색)
                lum = A.mean(2); vis = Wt > 0; nvw = vis.sum(0); bad = np.zeros_like(vis); sel = nvw >= 3
                if sel.any(): med = np.nanmedian(np.where(vis[:, sel], lum[:, sel], np.nan), axis=0); bad[:, sel] = vis[:, sel] & (np.abs(lum[:, sel] - med) > 0.15 * med + 12)
                two = nvw == 2
                if two.any(): mx = np.where(vis[:, two], lum[:, two], -1).max(0); bad[:, two] = vis[:, two] & (lum[:, two] < mx - (0.15 * mx + 12))
                bad = np.stack([cv2.dilate(cv2.morphologyEx(b.reshape(th, tw).astype(np.uint8), cv2.MORPH_OPEN, np.ones((7, 7), np.uint8)), np.ones((5, 5), np.uint8)).ravel() > 0 for b in bad]) & vis
                Wt = Wt * ~bad                                                                          # 7 텍셀 넘는 덩어리만 뺌(텍셀마다 따로 빼면 조명 테두리에서 사진이 번갈아 바뀌어 톱니가 됐다)
                # B. 자리마다 가장 좋은 사진 위주: 무게 ** BP(6) 를 σ 3 텍셀로만 흐림 → 한 자리는 사실상 한 장, 바뀌는 경계만 좁게 섞임(무게² · σ 6 은 여러 장이 섞여 흐렸다)
                BP, BS = float(os.environ.get("S2S_PB_P", "6")), float(os.environ.get("S2S_PB_SIG", "3")); Wn = Wt / np.maximum(Wt.max(), 1e-12)
                Wg = np.stack([cv2.GaussianBlur((w ** BP).reshape(th, tw), (0, 0), BS).ravel() * (w > 0) for w in Wn]); s = Wg.sum(0); o_ = (A * Wg[..., None]).sum(0) / np.maximum(s, 1e-12)[:, None]
            else:                                                                                       # 판: 무게가 최고의 절반 넘는 사진만, 3장 넘게 본 텍셀은 가운데값(판 앞 케이블이 빠지게)
                wmax = Wt.max(0); Wk = Wt * (Wt >= 0.5 * wmax[None]); s = Wk.sum(0); o_ = (A * Wk[..., None]).sum(0) / np.maximum(s, 1e-9)[:, None]
                km = Wt >= 0.2 * wmax[None]; nk = km.sum(0) * (s > 0); sel = nk >= 3
                if sel.any(): o_[sel] = np.nanmedian(np.where(km[:, sel, None], A[:, sel], np.nan), axis=0)
            o_ = o_.reshape(th, tw, 3); s = s.reshape(th, tw)
            acc_img[r0:r1, c0:c1] = o_[r0 - ra:r1 - ra, c0 - ca:c1 - ca]; seen[r0:r1, c0:c1] = s[r0 - ra:r1 - ra, c0 - ca:c1 - ca] > 0
    return acc_img, seen


def pushpull(img_f, seen):
    """안 보인 텍셀을 둘레 색으로 부드럽게 메움: 반씩 줄인 단계를 쌓아 비율 평균 → 거꾸로 키우며 빈 곳만 채움(cv2.inpaint 는 넓은 구멍에 줄무늬가 생겼다)"""
    lv = [(img_f * seen[..., None], seen.astype(np.float32))]
    while min(lv[-1][1].shape) > 2 and (lv[-1][1] <= 1e-6).any():
        c, w = lv[-1]; sz = (max(w.shape[1] // 2, 1), max(w.shape[0] // 2, 1)); lv.append((cv2.resize(c, sz, interpolation=cv2.INTER_AREA), cv2.resize(w, sz, interpolation=cv2.INTER_AREA)))
    c, w = lv[-1]; f = c / np.maximum(w, 1e-6)[..., None]; f[w <= 1e-6] = (img_f[seen].mean(0) if seen.any() else 128)
    for c_, w_ in reversed(lv[:-1]):
        upf = cv2.resize(f, (w_.shape[1], w_.shape[0]), interpolation=cv2.INTER_LINEAR); a_ = np.clip(w_ * 2, 0, 1)[..., None]
        f = c_ / np.maximum(w_, 1e-6)[..., None] * a_ + upf * (1 - a_)
    return np.where(seen[..., None], img_f, f)


def finish(img_f, seen, mask):
    """→ (그림 uint8, 범위 안 본 비율). 안 보인 텍셀은 pushpull 로 둘레 색을 부드럽게."""
    cover = float(seen[mask].mean()) if mask is not None and mask.any() else float(seen.mean())          # 천장: 범위 안에서만 셈(긴 복도는 네모 상자의 대부분이 범위 밖)
    if seen.any() and not seen.all(): img_f = pushpull(img_f.astype(np.float32), seen)
    return np.clip(img_f, 0, 255).astype(np.uint8), cover


def orig_raster(idx, bx0, by0, su, sv, nu, nv):
    """같은 층 원래 천장 판(평면 텍스처)의 색을 굽는 격자로 옮김 → (색 float, 덮은 텍셀)"""
    img = np.zeros((nv, nu, 3), np.float32); m = np.zeros((nv, nu), bool)
    for i in idx:
        d = np.load(os.path.join(src, f"sheet_{i:03d}.npz")); V, F, UV = d["v"], d["f"], d["uv"]; tex = cv2.imread(os.path.join(src, f"sheet_{i:03d}.jpg"))
        if len(F) == 0 or tex is None: continue
        tex = np.ascontiguousarray(tex[:, :, ::-1]); th, tw = tex.shape[:2]; mi = np.zeros((nv, nu), np.uint8); pc = np.c_[(V[:, 0] - bx0) / su - 0.5, (V[:, 1] - by0) / sv - 0.5]
        for f in F: cv2.fillPoly(mi, [np.round(pc[f]).astype(np.int32)], 1)
        Ah = np.c_[V[:, :2], np.ones(len(V))]; Afit = np.linalg.lstsq(Ah, UV, rcond=None)[0]
        if np.abs(Ah @ Afit - UV).max() > 0.01: print(f"  원래 판 {i}: uv 가 평면이 아님 — 건너뜀", flush=True); continue
        jj, ii = np.nonzero(mi); uv_ = np.c_[bx0 + (ii + 0.5) * su, by0 + (jj + 0.5) * sv, np.ones(len(ii))] @ Afit
        cu, cv_ = (uv_[:, 0] * tw - 0.5).astype(np.float32), ((1 - uv_[:, 1]) * th - 0.5).astype(np.float32)
        for c0 in range(0, len(ii), 30000):
            sl = slice(c0, c0 + 30000); img[jj[sl], ii[sl]] = cv2.remap(tex, cu[sl, None], cv_[sl, None], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)[:, 0]
        m[jj, ii] = True
    return img, m


def match_to(base, bm, img_f, seen, px):
    """구운 색을 원래 판 색에 맞춤: 둘 다 있는 텍셀의 로그 비율 → 전체 가운데값 + 둘레 60 cm 로 흐린 자리 차이(원래 판에서 멀면 전체 값만)"""
    lb, lo = base.mean(2), img_f.mean(2); m = bm & seen & (lb > 25) & (lb < 235) & (lo > 25) & (lo < 235)
    if m.sum() < 500: return img_f, None
    lr = np.log(base + 1) - np.log(img_f + 1); g0 = np.median(lr[m], 0); f = max(1, int(round(0.08 / px))); sz = (max(img_f.shape[1] // f, 1), max(img_f.shape[0] // f, 1))
    ms = cv2.resize(m.astype(np.float32), sz, interpolation=cv2.INTER_AREA); num = cv2.resize(np.where(m[..., None], lr - g0, 0).astype(np.float32), sz, interpolation=cv2.INTER_AREA)
    sig = 0.6 / (px * f); bn, bw = cv2.GaussianBlur(num, (0, 0), sig), cv2.GaussianBlur(ms, (0, 0), sig)
    fld = bn / np.maximum(bw, 1e-4)[..., None] * np.clip(bw / 0.05, 0, 1)[..., None]
    fld = cv2.resize(fld, (img_f.shape[1], img_f.shape[0]), interpolation=cv2.INTER_LINEAR) + g0
    return img_f * np.exp(np.clip(fld, -0.7, 0.7)), np.round(np.exp(g0), 3).tolist()


def grid_mesh(emit, o, u, v, W, H, n, bs):
    """판 메쉬: bs × bs 텍셀 칸이 꽉 차면 네모 하나, 가장자리 칸은 텍셀마다 네모(5 cm 칸 그대로 두면 판 테두리가 계단 · 톱니로 보였다) → (v, f, uv)"""
    nv, nu = emit.shape; NB, MB = -(-nv // bs), -(-nu // bs); E = np.zeros((NB * bs, MB * bs), bool); E[:nv, :nu] = emit; Eb = E.reshape(NB, bs, MB, bs); full = Eb.all((1, 3)); part = Eb.any((1, 3)) & ~full
    jj, ii = np.nonzero(full); Rq = [np.c_[jj * bs, np.minimum((jj + 1) * bs, nv), ii * bs, np.minimum((ii + 1) * bs, nu)]]
    pt = np.repeat(np.repeat(part, bs, 0), bs, 1)[:nv, :nu] & emit; tj, ti = np.nonzero(pt); Rq.append(np.c_[tj, tj + 1, ti, ti + 1]); Rq = np.vstack(Rq).astype(np.float64)
    r0, r1, c0, c1 = Rq.T; cr = np.stack([np.c_[r0, c0], np.c_[r0, c1], np.c_[r1, c1], np.c_[r1, c0]], 1).reshape(-1, 2)          # 네모마다 꼭짓점 4개
    Vs = o + u * (cr[:, 1] * W / nu)[:, None] + v * ((nv - cr[:, 0]) * H / nv)[:, None]; UV = np.c_[cr[:, 1] / nu, (nv - cr[:, 0]) / nv]; b = np.arange(len(Rq))[:, None] * 4
    F = np.vstack([np.c_[b, b + 1, b + 2], np.c_[b, b + 2, b + 3]]) if np.dot(np.cross(u, v), n) > 0 else np.vstack([np.c_[b, b + 2, b + 1], np.c_[b, b + 3, b + 2]])
    return Vs.astype(np.float32), F.astype(np.int64), UV.astype(np.float32)


def save_sheet(o, u, v, W, H, img, nrm, kind, info):
    k = len(glob.glob(os.path.join(out, "sheet_*.npz"))); V = np.array([o, o + u * W, o + u * W + v * H, o + v * H], np.float32); uv = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.float32)
    f = np.array([[0, 1, 2], [0, 2, 3]]) if np.dot(np.cross(u, v), nrm) > 0 else np.array([[0, 2, 1], [0, 3, 2]])
    np.savez(os.path.join(out, f"sheet_{k:03d}.npz"), v=V, f=f, uv=uv); cv2.imwrite(os.path.join(out, f"sheet_{k:03d}.jpg"), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])
    res["sheets"].append(dict(kind=kind, n=np.round(nrm, 4).tolist(), d=float(np.dot(nrm, o)), area=round(float(W * H), 3), **info))


# ---- 할 일 모으기 ----
jobs = []                                                                                               # (이름, o, u, v, W, H, n, 마스크 또는 None, kind, info)
if "--no-ceiling" not in sys.argv:
    ce = [(i, s) for i, s in enumerate(res["sheets"]) if s.get("kind") == "horiz" and s["n"][2] < -0.9]
    if ce:
        def ras(idx, x0, y0, nx, ny):
            m = np.zeros((ny, nx), np.uint8)
            for i in idx:
                d = np.load(os.path.join(src, f"sheet_{i:03d}.npz")); V = d["v"]
                for f in d["f"]: cv2.fillPoly(m, [np.round((V[f, :2] - [x0, y0]) / 0.02).astype(np.int32)], 1)
            return m > 0
        FS = [i for i, s in enumerate(res["sheets"]) if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]
        allv = np.vstack([np.load(os.path.join(src, f"sheet_{i:03d}.npz"))["v"] for i in FS + [c[0] for c in ce]]); x0, y0 = allv[:, :2].min(0) - 0.1; nx, ny = (np.ceil((allv[:, :2].max(0) + 0.1 - [x0, y0]) / 0.02)).astype(int) + 1
        foot0 = ndi.binary_fill_holes(ndi.binary_closing(ras(FS, x0, y0, nx, ny), iterations=10)); lv = []
        for i, s in sorted(ce, key=lambda t: -t[1].get("area", 0)):                                    # 천장 층 묶기: 8 cm 안은 같은 층(복도는 6.6 cm 차이 두 층으로 갈려 한쪽만 구워 구멍 · 찢어진 테두리가 났다)
            z = -float(s["d"]); hit = next((q for q in lv if abs(q["z"] - z) <= 0.08), None)
            if hit: hit["idx"].append(i); hit["area"] += s.get("area", 0)
            else: lv.append(dict(z=z, idx=[i], area=s.get("area", 0)))
        for li, Lv in enumerate(lv):                                                                    # 가장 넓은 층 + 2 m² 넘는 다른 층(강의실의 높은 천장 칸)도 각각 그 높이에서 구움
            if li > 0 and Lv["area"] < 2.0: continue
            zc = Lv["z"]; same = Lv["idx"]; samel = ras(same, x0, y0, nx, ny); others = ndi.binary_dilation(ras([i for q in lv if q is not Lv for i in q["idx"]], x0, y0, nx, ny), iterations=5)
            foot = ndi.binary_fill_holes(ndi.binary_closing((foot0 | samel) if li == 0 else samel, iterations=25 if li == 0 else 10))   # 가장 넓은 층은 바닥 범위까지(바닥 판은 가구 밑에서 비어 그 위 천장이 빠졌었다)
            fill = foot & ~others; fill_e = ndi.binary_dilation(fill, iterations=4) & ~others; yy, xx = np.nonzero(fill_e)      # fill_e: 8 cm 넓혀 벽 뒤로 밀어 넣음(벽과 천장 판 사이 틈으로 배경이 보여 찢어진 테두리)
            if not len(yy) or not fill.any(): continue
            cov0 = float((samel & fill).sum() / fill.sum()); mode = CEIL if CEIL in ("keep", "replace") else ("keep" if cov0 >= 0.6 else "replace")
            bx0, by0, bx1, by1 = x0 + xx.min() * 0.02, y0 + yy.min() * 0.02, x0 + (xx.max() + 1) * 0.02, y0 + (yy.max() + 1) * 0.02; W, H = bx1 - bx0, by1 - by0
            px_c = max(PX, max(W, H) / 4096)                                                            # 큰 복도는 칸을 키워 그림이 4096 을 넘지 않게
            zs = zc - vt.OFF + (0.004 if mode == "keep" else 0.0)                                       # keep: 원래 판보다 4 mm 위(아래에서 보면 원래 판이 앞)
            o = np.array([bx0, by1, zs]); u = np.array([1.0, 0, 0]); v = np.array([0, -1.0, 0])          # 아래에서 볼 때 바르게: u = x, v = −y
            print(f"천장 층 {li}: 높이 {zc:.2f} m · 범위 {W:.1f} × {H:.1f} m · 원래 판 {len(same)}장이 덮은 비율 {cov0:.2f} → {mode}", flush=True)
            jobs.append(("천장", o, u, v, W, H, np.array([0, 0, -1.0]), (fill, samel, x0, y0, bx0, by1, fill_e), "photobake_ceiling",
                         dict(z=round(zc, 3), px=round(px_c, 4), mode=mode, orig_cover=round(cov0, 2), same=same, replaced=same if mode == "replace" else [])))
if "--no-panels" not in sys.argv:
    for p in res.get("desk_panels", []):
        n = np.array(p["normal"], float); c = np.array(p["center"], float); t = np.cross(up, n); t /= np.linalg.norm(t); hw = p["width"] / 2; z0, z1 = zf + p["z0"], zf + p["z1"]; th = p.get("thick_cm", 2.0) / 200 + 0.002
        for sg in (1, -1): jobs.append(("책상 옆판", np.r_[c[:2], 0] + n * sg * th - t * hw * sg + up * z0, t * sg, up, 2 * hw, z1 - z0, n * sg, None, "photobake_panel", dict(src="desk_panel")))
    for p in res.get("partitions", []):
        n = np.array(p["normal"], float); c = np.array(p["center"], float); t = np.cross(up, n); t /= np.linalg.norm(t); hw = p["width"] / 2; zt = c[2] - p["height"] / 2; th = p.get("thick_cm", 3.0) / 200 + 0.002
        for sg in (1, -1): jobs.append(("가림판", np.r_[c[:2], 0] + n * sg * th - t * hw * sg + up * zt, t * sg, up, 2 * hw, p["height"], n * sg, None, "photobake_panel", dict(src="partition")))
if "--join" in sys.argv:                                                                                 # 모서리 띠(사용자: "늘이기만 하지 말고 늘인 곳에 사진을 구워야")
    import junction_strips as JS
    for s_ in JS.find_strips(src, res): jobs.append(("모서리", s_["o"], s_["u"], s_["v"], s_["W"], s_["H"], s_["n"], s_["mask"], "photobake_join", s_["info"]))
print(f"모서리 띠 {sum(j[0] == '모서리' for j in jobs)}개 · ", end="")
print(f"굽을 판 {len(jobs)}장 (천장 {sum(j[0] == '천장' for j in jobs)} · 책상 옆판 {sum(j[0] == '책상 옆판' for j in jobs)} · 가림판 {sum(j[0] == '가림판' for j in jobs)})", flush=True)

# ---- 프레임 고르기 · 한꺼번에 꺼내기 ----
plan = []
for jb in jobs:
    name, o, u, v, W, H, n, mk, kind, info = jb
    if name == "천장":                                                                                  # 넓은 천장: 범위를 3 m 칸으로 나눠 칸마다 프레임을 고름
        fillm, _, x0, y0, bx0, by1, _ = mk; pk = set()
        for gx in np.arange(bx0 + 1.5, bx0 + W, 3.0):
            for gy in np.arange(by1 - H + 1.5, by1, 3.0):
                ix, iy = int((gx - x0) / 0.02), int((gy - y0) / 0.02)
                if 0 <= iy < fillm.shape[0] and 0 <= ix < fillm.shape[1] and fillm[max(iy - 75, 0):iy + 75, max(ix - 75, 0):ix + 75].any(): pk |= set(choose(np.array([gx, gy, o[2]]), n, k=4, dmax=6.0))
        plan.append(sorted(pk))
    elif name == "모서리":                                                                              # 긴 띠: 1.5 m 마다 프레임 3장
        pk = set()
        for tt in np.arange(min(0.75, W / 2), W, 1.5): pk |= set(choose(o + u * tt + v * H / 2, n, k=3))
        plan.append(sorted(pk))
    else: plan.append(choose(o + u * W / 2 + v * H / 2, n))
need = sorted({int(rows[j]) + views.VSHIFT for p in plan for j in p}); frames = vt.read_frames(cam["video"], need) if need else {}
for r, img in frames.items(): SHARP[r - views.VSHIFT] = sharp(img)
if SHARP: med = np.median(list(SHARP.values())); SHARP.update({k: float(np.clip(v_ / med, 0.3, 2.0)) for k, v_ in SHARP.items()})
print(f"프레임 {len(frames)}장 꺼냄 ({time.time() - t0:.0f}초)", flush=True)

# ---- 굽기 ----
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); stat = []; kill = np.zeros(len(drop), bool)
for jb, picks in zip(jobs, plan):
    name, o, u, v, W, H, n, mk, kind, info = jb; t1 = time.time()
    if name == "모서리":
        P, nu, nv = rect_points(o, u, v, W, H, PX); m = cv2.resize(mk.astype(np.uint8), (nu, nv), interpolation=cv2.INTER_NEAREST) > 0
        g = solve_gain(P, n, picks, m, False); img_f, seen = bake(P, n, picks, m, g, False, False)
        emit = m & (cv2.dilate(seen.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0)                    # 아무 프레임도 못 본 띠는 만들지 않음(둘레 색으로 채운 빈 띠가 되므로)
        if emit.sum() < 30: stat.append(dict(name=name, frames=len(picks), skipped=True, **info)); continue
        img, cov = finish(img_f, seen, m); k = len(glob.glob(os.path.join(out, "sheet_*.npz"))); Vs, Fs, UV = grid_mesh(emit, o, u, v, W, H, n, 5)
        np.savez(os.path.join(out, f"sheet_{k:03d}.npz"), v=Vs, f=Fs, uv=UV); cv2.imwrite(os.path.join(out, f"sheet_{k:03d}.jpg"), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])
        res["sheets"].append(dict(kind=kind, n=np.round(n, 4).tolist(), d=float(n @ o), area=round(float(emit.sum() * W * H / (nu * nv)), 3), **info))
        if "C3" not in JC: V_, F_ = G["Visual"][0], G["Visual"][1]; JC["C3"] = V_[F_].mean(1); fn_ = np.cross(V_[F_[:, 1]] - V_[F_[:, 0]], V_[F_[:, 2]] - V_[F_[:, 0]]); JC["FN"] = fn_ / np.maximum(np.linalg.norm(fn_, axis=1, keepdims=True), 1e-12)
        rel = JC["C3"] - o; au, av, an = rel @ u, rel @ v, rel @ n; cand = np.flatnonzero((au >= 0) & (au < W) & (av >= 0) & (av < H) & (an > -0.05) & (an < 0.03) & (np.abs(JC["FN"] @ n) > 0.7))
        inner = cv2.erode(emit.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0                          # 띠가 덮는 곳(가장자리 2 cm 안쪽)의, 띠와 같은 방향 · 4 cm 안 원래 면만 지움(구멍이 나지 않게)
        ci = np.clip((au[cand] / W * nu).astype(int), 0, nu - 1); ri = np.clip(nv - 1 - (av[cand] / H * nv).astype(int), 0, nv - 1); kj = cand[inner[ri, ci]]; kill[kj] = True
        stat.append(dict(name=name, frames=len(picks), coverage=round(cov, 2), emit_m=round(float(emit.any(0).mean() * W), 2), faces=int(len(kj)), **info)); continue
    if name != "천장":
        P, nu, nv = rect_points(o, u, v, W, H, PX); g = solve_gain(P, n, picks, None, False); img_f, seen = bake(P, n, picks, None, g, False, False); img, cov = finish(img_f, seen, None)
        if cov < 0.2: stat.append(dict(name=name, frames=len(picks), coverage=round(cov, 2), skipped=True)); continue
        save_sheet(o, u, v, W, H, img, n, kind, info); stat.append(dict(name=name, frames=len(picks), coverage=round(cov, 2), size_m=[round(W, 2), round(H, 2)])); continue
    PXs = info["px"]; P, nu, nv = rect_points(o, u, v, W, H, PXs); fillm, samel, x0, y0, bx0, by1, fill_e = mk; ray_scene(info["z"]); front_masks(picks, info["z"])
    ix = np.clip(((P[..., 0] - x0) / 0.02).astype(int), 0, fillm.shape[1] - 1); iy = np.clip(((P[..., 1] - y0) / 0.02).astype(int), 0, fillm.shape[0] - 1); mask = (fill_e if info["mode"] == "replace" else fillm)[iy, ix]
    g = solve_gain(P, n, picks, mask, True); SHIFT.clear()
    if os.environ.get("S2S_PB_ALIGN", "1") == "1": align_frames(P, n, picks, mask, g, (bx0, by1 - H, W / nu, H / nv))
    img_f, seen = bake(P, n, picks, mask, g, True, True); st = dict(name=name, mode=info["mode"], orig_cover=info["orig_cover"], frames=len(picks), gained=len(g))
    if info["mode"] == "keep":
        oimg, om = orig_raster(info["same"], bx0, by1 - H, W / nu, H / nv, nu, nv); om &= mask
        img_f, g0 = match_to(oimg, om, img_f, seen, PXs); img_f = np.where(om[..., None], oimg, img_f); gap = mask & ~om
        cov = float(seen[gap].mean()) if gap.any() else 1.0; near = ndi.binary_dilation(seen & gap, iterations=int(np.ceil(0.10 / PXs)))
        seen = seen | om; emit = (gap & near) | (mask & om & ~ndi.binary_erosion(om, iterations=int(np.ceil(0.04 / PXs))))   # 빈 곳 가운데 본 곳(+10 cm)만 — 아무도 안 본 넓은 빈 곳은 메우면 번져(조명 옆 얼룩) 원래 면을 그대로 둠
        jj_, ii_ = np.nonzero(gap & near); kill_m = np.zeros_like(fillm)
        kill_m[np.clip(((by1 - H + (jj_ + 0.5) * H / nv) - y0) / 0.02, 0, fillm.shape[0] - 1).astype(int), np.clip(((bx0 + (ii_ + 0.5) * W / nu) - x0) / 0.02, 0, fillm.shape[1] - 1).astype(int)] = True
        st.update(match_gain=g0, gap_m2=round(float(gap.sum() * PXs * PXs), 1), filled_m2=round(float((gap & near).sum() * PXs * PXs), 1))
    else:
        emit, kill_m, cov = mask, fillm, None
        oimg, om = orig_raster(info["same"], bx0, by1 - H, W / nu, H / nv, nu, nv); om &= mask                # replace 에서도 원래 판 색을 대신 쓸 곳: 아무 사진도 못 본 곳 · 원래 판보다 훨씬 어둡게 구운 덩어리(복도 끝이 검게 구워졌다)
        if om.any():
            dark = seen & om & (img_f.mean(2) < 0.45 * np.maximum(oimg.mean(2), 1)) & (oimg.mean(2) > 60)
            dark = cv2.morphologyEx(dark.astype(np.uint8), cv2.MORPH_OPEN, np.ones((9, 9), np.uint8)) > 0; seen_ok = seen & ~dark
            matched, g0 = match_to(oimg, om & seen_ok, img_f, seen_ok, PXs); use = om & ~seen_ok
            if g0 is not None: oimg = oimg / np.exp(np.log(np.maximum(np.array(g0), 1e-3)))[None, None]     # 원래 판 색을 구운 쪽 밝기에 맞춤(match_to 의 반대 방향)
            img_f = np.where(use[..., None], oimg, img_f); seen = seen_ok | use; st.update(orig_fallback_m2=round(float(use.sum() * PXs * PXs), 1), dark_m2=round(float(dark.sum() * PXs * PXs), 1))
    img, cov_all = finish(img_f, seen, mask); cov = cov_all if cov is None else cov; st.update(coverage=round(cov, 2), size_m=[round(W, 2), round(H, 2)], px_cm=round(100 * PXs, 1))
    if (info["mode"] == "replace" and cov < 0.2) or not emit.any(): st["skipped"] = True; stat.append(st); continue
    k = len(glob.glob(os.path.join(out, "sheet_*.npz"))); Vs, Fs, UV = grid_mesh(emit, o, u, v, W, H, n, max(1, int(round(0.05 / PXs))))
    np.savez(os.path.join(out, f"sheet_{k:03d}.npz"), v=Vs, f=Fs, uv=UV); cv2.imwrite(os.path.join(out, f"sheet_{k:03d}.jpg"), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])
    res["sheets"].append(dict(kind=kind, n=[0, 0, -1.0], d=-float(o[2]), area=round(float(emit.mean() * W * H), 2), **{k_: v_ for k_, v_ in info.items() if k_ != "same"}))
    for i in info.get("replaced", []):                                                                  # replace: 같은 층의 원래 천장 판 비우기(번호는 그대로 둠)
        np.savez(os.path.join(out, f"sheet_{i:03d}.npz"), v=np.zeros((0, 3), np.float32), f=np.zeros((0, 3), np.int64), uv=np.zeros((0, 2), np.float32)); res["sheets"][i]["replaced_by_photobake"] = True
    V_, F_ = G["Visual"][0], G["Visual"][1]; c3 = V_[F_].mean(1); ixx = ((c3[:, 0] - x0) / 0.02).astype(int); iyy = ((c3[:, 1] - y0) / 0.02).astype(int); inr = (ixx >= 0) & (iyy >= 0) & (ixx < kill_m.shape[1]) & (iyy < kill_m.shape[0])
    hit = np.zeros(len(c3), bool); hit[inr] = kill_m[iyy[inr], ixx[inr]]; kill |= hit & (c3[:, 2] > info["z"] - 0.12) & (c3[:, 2] < info["z"] + 0.15)          # 새 판이 덮는 곳의 천장 12 cm 안 울퉁불퉁한 원래 면
    st.update(tris=int(len(Fs)), s=round(time.time() - t1, 1)); stat.append(st)
np.save(os.path.join(out, "visual_drop.npy"), drop | kill); res["photobake"] = dict(items=stat, faces_removed=int(kill.sum()), s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
print(f"구운 판 {sum(not s_.get('skipped') for s_ in stat)}장 · 건너뜀 {sum(bool(s_.get('skipped')) for s_ in stat)} · 천장 울퉁불퉁 면 지움 {int(kill.sum())} · {time.time() - t0:.0f}초"); [print("  ", s_) for s_ in stat if s_["name"] == "천장" or (s_.get("skipped") and s_["name"] != "모서리")]
J_ = [s_ for s_ in stat if s_["name"] == "모서리"]
if J_: print(f"모서리 띠: 만든 것 {sum(not s_.get('skipped') for s_ in J_)} · 못 봐서 안 만든 것 {sum(bool(s_.get('skipped')) for s_ in J_)} · 길이 {sum(s_.get('emit_m', 0) for s_ in J_):.1f} m · 덮여서 지운 원래 면 {sum(s_.get('faces', 0) for s_ in J_)}")
