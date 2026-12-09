"""YOLO 라벨로 물건 정점 색 다시 칠하기 — 흰 책상에 의자의 검은 색이 번진 것을 없앰. (시험용, 기본 흐름에 안 넣음)
python vt_semcolor.py <작업> <vt 출력(바탕)> <새 출력> [--nfr=400] [--box=x0,y0,x1,y1]
원인: 엔진 메쉬의 정점 색은 사진에서 그 자리 색을 모은 것인데, 사진이 몇 cm 어긋나 책상 가장자리 · 얇은 다리 정점에 바로 옆 의자 · 바닥 화소가 섞인다.
방법: yolo_masks.py 의 마스크(사람 · 의자 · 책상)로
 1) 정점마다 라벨을 투표(여러 프레임에서 그 정점이 비친 화소의 라벨, LiDAR 깊이가 맞는 것만)
 2) 의자 · 책상 · 사람 라벨 정점은 '같은 라벨 화소'만으로 색을 다시 모음 — 라벨 경계 2 칸(≈ 15 화소)은 안 씀
 3) 방 전체 밝기는 지금 색과 같게(가운데값 비율로 맞춤). 벽 · 바닥(라벨 없음) 정점 색은 그대로.
--box: 이 사각형(바닥 평면 x, y m) 안 정점만 바꿈 — 한 곳에서 먼저 시험.
"""
import sys, os, json, shutil, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes"))
import numpy as np, cv2, vtc, views
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
NFR = int(opt("nfr", 400)); BOX = [float(x) for x in opt("box", "").split(",")] if opt("box", "") else None; t0 = time.time()
SW, SH = 960, 720
cam = vtc.cameras(job); rows = np.asarray(cam["row"]).astype(int); T = cam["T"]; KW = cam["K"]; FX, FY, CX, CY = np.array(KW[2:]) * (SW / KW[0])
G = vtc.read_prims(vtc.usd_path(job)); V0, F0, C0 = G["Visual"]; drop = np.load(os.path.join(src, "visual_drop.npy"))
Vp = np.load(os.path.join(src, "visual_points.npy")) if os.path.exists(os.path.join(src, "visual_points.npy")) else V0
Cnow = np.load(os.path.join(src, "visual_colors.npy")) if os.path.exists(os.path.join(src, "visual_colors.npy")) else C0
lin = lambda x: vtc.srgb2lin(np.clip(x, 0, 1)).astype(np.float32)
srgb = lambda x: np.clip(vtc.lin2srgb(np.clip(x, 0, None)), 0, 1).astype(np.float32)
d = np.load(os.path.join(job, "yolo_masks.npz")); GR = ["person", "chair", "table"]
LAB = np.zeros((len(d["j"]), 192, 256), np.uint8)                                                        # 0 없음 · 1 사람 · 2 의자 · 3 책상
for i, g in enumerate(GR): LAB[np.unpackbits(d[g], axis=-1)[..., :256].astype(bool)] = i + 1
JI = {int(j): i for i, j in enumerate(d["j"])}

F = F0[~drop]; used = np.unique(F); P = Vp[used].astype(np.float64)
vn = np.zeros((len(Vp), 3)); fn = np.cross(Vp[F[:, 1]] - Vp[F[:, 0]], Vp[F[:, 2]] - Vp[F[:, 0]])
for c in range(3): np.add.at(vn, F[:, c], fn)
NRM = vn[used] / np.maximum(np.linalg.norm(vn[used], axis=1, keepdims=True), 1e-12)
if BOX is not None: inb = (P[:, 0] >= BOX[0]) & (P[:, 0] <= BOX[2]) & (P[:, 1] >= BOX[1]) & (P[:, 1] <= BOX[3]); used, P, NRM = used[inb], P[inb], NRM[inb]
NV = len(used); print(f"정점 {NV:,}개", flush=True)
VOTE = np.zeros((NV, 4), np.float32); CS = np.zeros((NV, 4, 3), np.float32); CW = np.zeros((NV, 4), np.float32)
BS = 0.5; bk = np.floor(P / BS).astype(np.int64); bkey, binv = np.unique(bk, axis=0, return_inverse=True); binv = binv.ravel(); order = np.argsort(binv, kind="stable")
bstart = np.searchsorted(binv[order], np.arange(len(bkey) + 1)); bctr = (bkey + 0.5) * BS
N = len(rows); step = max(1, int(np.ceil(N / NFR))); KF = [j for j in range(step // 2, N, step) if j in JI]
k5 = np.ones((5, 5), np.uint8)
for c0 in range(0, len(KF), 60):
    ch = KF[c0:c0 + 60]; fr = vtc.read_frames_exact(cam["video"], [rows[j] + views.VSHIFT for j in ch])
    for j in ch:
        im = fr.get(int(rows[j]) + views.VSHIFT)
        if im is None: continue
        img = lin(cv2.resize(im, (SW, SH), interpolation=cv2.INTER_AREA).astype(np.float32) / 255)
        c = T[j][:3, 3]; R = T[j][:3, :3]; dv = bctr - c; bs = np.flatnonzero((np.linalg.norm(dv, axis=1) < 5.4) & (dv @ R[:, 2] > -0.5))
        if not len(bs): continue
        idx = order[np.concatenate([np.arange(bstart[b], bstart[b + 1]) for b in bs])]
        X = (P[idx] - c) @ R; z = X[:, 2]; ok = z > 0.3; zz = np.maximum(z, 1e-3); u = FX * X[:, 0] / zz + CX; v = FY * X[:, 1] / zz + CY
        ok &= (u > 0.02 * SW) & (u < 0.98 * SW) & (v > 0.02 * SH) & (v < 0.98 * SH)
        dd_ = P[idx] - c; L = np.linalg.norm(dd_, axis=1); cosv = np.abs((dd_ * NRM[idx]).sum(1)) / np.maximum(L, 1e-6); ok &= (L < 5.0) & (cosv > 0.2)
        D = vtc.read_depth(cam["depth"][j]); sd = D.shape[1] / SW; di = np.clip((v * sd).astype(int), 0, D.shape[0] - 1), np.clip((u * sd).astype(int), 0, D.shape[1] - 1)
        dd = D[di]; ok &= (dd > 0.2) & (np.abs(dd - z) < 0.03 + 0.01 * z)
        io = np.flatnonzero(ok)
        if len(io) < 50: continue
        lab = LAB[JI[j]]; li = (np.clip((v[io] * 192 / SH).astype(int), 0, 191), np.clip((u[io] * 256 / SW).astype(int), 0, 255)); lv = lab[li]
        edge = (cv2.dilate(lab, k5) != cv2.erode(lab, k5))[li]                                         # 라벨이 바뀌는 곳 둘레 2 칸 — 어느 쪽인지 모름
        w = (cosv[io] ** 2 / np.maximum(L[io], 0.7) ** 2).astype(np.float32); col = np.zeros((len(io), 3), np.float32)
        for c1 in range(0, len(io), 30000):
            ic = slice(c1, c1 + 30000); col[ic] = cv2.remap(img, u[io][ic].astype(np.float32)[:, None], v[io][ic].astype(np.float32)[:, None], cv2.INTER_LINEAR)[:, 0]
        gi = idx[io]; ne = ~edge
        np.add.at(VOTE, (gi[ne], lv[ne]), w[ne])
        np.add.at(CS, (gi[ne], lv[ne]), w[ne, None] * col[ne]); np.add.at(CW, (gi[ne], lv[ne]), w[ne])
    del fr
    print(f"  {min(c0 + 60, len(KF))}/{len(KF)} 프레임 ({time.time() - t0:.0f}초)", flush=True)
nvote = (VOTE > 0).sum(1); lab_v = np.argmax(VOTE, 1); conf = VOTE.max(1) / np.maximum(VOTE.sum(1), 1e-12)
obj = (lab_v > 0) & (conf > 0.6) & (CW[np.arange(NV), lab_v] > 0) & (VOTE.sum(1) > 0)
newc = CS[np.arange(NV), lab_v] / np.maximum(CW[np.arange(NV), lab_v], 1e-12)[:, None]
cur = lin(Cnow[used]); okr = obj & (cur.mean(1) > 0.01) & (newc.mean(1) > 0.01)
gain = np.exp(np.median(np.log(cur[okr] + 1e-3) - np.log(newc[okr] + 1e-3), 0)) if okr.sum() > 100 else np.ones(3)   # 방 전체 밝기는 지금 색과 같게
C_out = Cnow.copy().astype(np.float32); C_out[used[obj]] = srgb(newc[obj] * gain[None])
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); np.save(os.path.join(out, "visual_colors.npy"), C_out)
cnt = {g: int(((lab_v == i + 1) & obj).sum()) for i, g in enumerate(GR)}
res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); res["sem_color"] = dict(frames=len(KF), vertices=NV, changed=cnt, gain=np.round(gain, 3).tolist(), box=BOX, s=round(time.time() - t0, 1))
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
print(f"다시 칠한 정점: " + " · ".join(f"{g} {n:,}" for g, n in cnt.items()) + f" (전체 {NV:,}) · 밝기 맞춤 {np.round(gain, 2).tolist()} · {time.time() - t0:.0f}초", flush=True)
