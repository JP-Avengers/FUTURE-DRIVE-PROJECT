"""YOLO 세그멘테이션으로 키프레임마다 사람(· 의자 · 책상) 마스크 — 텍스처 · 색 맞추기에서 그 화소를 빼려고.
python yolo_masks.py <작업> [--model=yolo11s-seg.pt] [--every=1] [--conf=0.3] [--check=<그림.jpg>]
사용자: "YOLO 를 활용할 수 있을까" → 강의실처럼 사람이 찍힌 촬영본에서 사람 색이 판 · 메쉬에 구워지지 않게.
결과: <작업>/yolo_masks.npz — j(키프레임 번호), person · chair · table (N, 192, 256 를 비트로 묶음, 깊이 지도와 같은 크기), 걸린 시간.
--check: 사람 화소가 많은 프레임 8장에 마스크를 빨갛게(의자 파랑 · 책상 초록) 겹친 그림.
설치(실험용, 엔진 requirements 에는 넣지 않음): torch 2.15 CPU · ultralytics 8.4.231 (AGPL-3.0). 이 PC 는 NVIDIA GPU 가 없어 CPU 로 돈다.
"""
import sys, os, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes"))
import numpy as np, cv2, vtc, views
from ultralytics import YOLO

a = [x for x in sys.argv[1:] if not x.startswith("--")]; job = a[0]
opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
MODEL, EVERY, CONF, CHECK = opt("model", "yolo11s-seg.pt"), int(opt("every", 1)), float(opt("conf", 0.3)), opt("check", "")
MW, MH = 256, 192
GROUPS = {"person": [0], "chair": [56, 57], "table": [60]}                                                # COCO: 사람 · 의자 · 소파 · 식탁(책상)
t0 = time.time(); cam = vtc.cameras(job); rows = np.asarray(cam["row"]).astype(int); KF = list(range(0, len(rows), EVERY))
model = YOLO(MODEL); cls_all = sorted({c for v in GROUPS.values() for c in v})
M = {g: np.zeros((len(KF), MH, MW), bool) for g in GROUPS}; tr = ti = 0.0; small = {}
for c0 in range(0, len(KF), 64):
    ch = KF[c0:c0 + 64]; t1 = time.time(); fr = vtc.read_frames_exact(cam["video"], [rows[j] + views.VSHIFT for j in ch]); tr += time.time() - t1
    ims, idx = [], []
    for i, j in enumerate(ch):
        im = fr.get(int(rows[j]) + views.VSHIFT)
        if im is None: continue
        ims.append(cv2.cvtColor(im, cv2.COLOR_RGB2BGR)); idx.append(c0 + i)
    del fr
    t1 = time.time()
    for b0 in range(0, len(ims), 16):
        res = model.predict(ims[b0:b0 + 16], imgsz=640, conf=CONF, classes=cls_all, verbose=False, device="cpu")
        for r, k in zip(res, idx[b0:b0 + 16]):
            if r.masks is None: continue
            H, W = r.orig_shape; sx, sy = MW / W, MH / H
            for poly, c in zip(r.masks.xy, r.boxes.cls.cpu().numpy().astype(int)):
                if len(poly) < 3: continue
                g = next(g for g, v in GROUPS.items() if c in v); cv = np.zeros((MH, MW), np.uint8)
                cv2.fillPoly(cv, [np.round(poly * [sx * 16, sy * 16]).astype(np.int32)], 1, shift=4); M[g][k] |= cv > 0
    ti += time.time() - t1
    if CHECK:
        for k, im in zip(idx, ims): small[k] = cv2.resize(im, (480, 360), interpolation=cv2.INTER_AREA)
    print(f"  {min(c0 + 64, len(KF))}/{len(KF)} 프레임 (영상 {tr:.0f}초 · YOLO {ti:.0f}초)", flush=True)
out = os.path.join(job, "yolo_masks.npz")
np.savez_compressed(out, j=np.array(KF), every=EVERY, model=MODEL, **{g: np.packbits(m, axis=-1) for g, m in M.items()})
fr_p = {g: float(m.any((1, 2)).mean()) for g, m in M.items()}; px_p = {g: float(m.mean()) for g, m in M.items()}
print(f"마스크 {len(KF)}장 → {out} · 그것이 보인 프레임 " + " · ".join(f"{g} {fr_p[g]:.2f}" for g in GROUPS) +
      " · 화소 " + " · ".join(f"{g} {px_p[g]:.3f}" for g in GROUPS) + f" · {time.time() - t0:.0f}초", flush=True)
if CHECK and small:
    order = np.argsort(-M["person"].sum((1, 2)))[:8]; tiles = []
    for k in order:
        if k not in small: continue
        im = small[k].copy()
        for g, col in (("table", (0, 200, 0)), ("chair", (255, 120, 0)), ("person", (0, 0, 255))):
            m = cv2.resize(M[g][k].astype(np.uint8), (480, 360), interpolation=cv2.INTER_NEAREST) > 0; im[m] = (0.5 * im[m] + 0.5 * np.array(col)).astype(np.uint8)
        cv2.putText(im, f"keyframe {KF[k]}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2); tiles.append(im)
    while len(tiles) % 4: tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(CHECK, np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]), [cv2.IMWRITE_JPEG_QUALITY, 88]); print(f"그림 {CHECK}", flush=True)
