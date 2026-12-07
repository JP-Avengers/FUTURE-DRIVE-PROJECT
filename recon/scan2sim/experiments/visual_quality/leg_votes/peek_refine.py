"""살펴보기: 맞출 때 안 쓴 사진 위에 깊이로 잡은 다리(파랑) · 사진 윤곽으로 고친 다리(빨강)를 겹쳐, 의자 둘레를 확대.
python peek_refine.py <작업> <dump/chairN> <출력.jpg> [장 수] [--new=<고친 줄 npz>] [--label=<빨강 설명>]"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views
from PIL import Image, ImageDraw, ImageFont
os.environ.pop("S2S_FRAME_SHIFT", None)
A_ = [x for x in sys.argv[1:] if not x.startswith("--")]; job, d, out = A_[:3]; n = int(A_[3]) if len(A_) > 3 else 6; OPT = lambda k, v: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), v)
R = np.load(OPT("new", os.path.join(d, "refined.npz"))); A = R["lines"]; B = np.load(os.path.join(d, "depth_legs.npz"))["lines"]; test = R["test"]
cam = vtc.cameras(job); VS = views.load(job, cam); allP = A[:, :3]
cand = []
for i in test:
    u, v, z = views.project(VS, int(i), allP); ok = (z > 0.3) & (u > 0) & (v > 0) & (u < 1920) & (v < 1440)
    if ok.mean() > 0.9: cand.append((float(np.median(z)), int(i)))
cand.sort(); ks = [k for _, k in cand[:: max(len(cand) // n, 1)][:n]]
fr = vtc.read_frames_exact(VS["video"], [k + views.VSHIFT for k in ks]); tiles = []
F = ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", 22)
for k in ks:
    im = cv2.cvtColor(fr[k + views.VSHIFT], cv2.COLOR_RGB2BGR); raw = im.copy(); u, v, z = views.project(VS, k, allP); x0, x1, y0, y1 = int(max(u.min() - 120, 0)), int(min(u.max() + 120, 1920)), int(max(v.min() - 120, 0)), int(min(v.max() + 120, 1440))
    for L, col in ((B, (255, 120, 0)), (A, (0, 0, 255))):
        for j in np.unique(L[:, 3]):
            q = L[L[:, 3] == j, :3]; uu, vv, _ = views.project(VS, k, q)
            for a0, b0, a1, b1 in zip(uu[:-1], vv[:-1], uu[1:], vv[1:]): cv2.line(im, (int(a0), int(b0)), (int(a1), int(b1)), col, 2, cv2.LINE_AA)
    c1, c2 = raw[y0:y1, x0:x1], im[y0:y1, x0:x1]; h = 420; sc = h / c1.shape[0]
    t = np.hstack([cv2.resize(c1, None, fx=sc, fy=sc), np.full((h, 6, 3), 255, np.uint8), cv2.resize(c2, None, fx=sc, fy=sc)])
    p = Image.fromarray(cv2.cvtColor(t, cv2.COLOR_BGR2RGB)); ImageDraw.Draw(p).text((8, 6), f"프레임 {k}", font=F, fill=(255, 255, 0)); tiles.append(np.asarray(p))
W = max(t.shape[1] for t in tiles); tiles = [np.hstack([t, np.full((t.shape[0], W - t.shape[1], 3), 255, np.uint8)]) for t in tiles]
rows = [np.hstack(tiles[i:i + 2]) if i + 1 < len(tiles) else np.hstack([tiles[i], np.full_like(tiles[i], 255)]) for i in range(0, len(tiles), 2)]
hd = Image.new("RGB", (rows[0].shape[1], 40), (20, 20, 20)); ImageDraw.Draw(hd).text((10, 6), "맞출 때 안 쓴 사진 · 왼쪽 = 사진 그대로, 오른쪽 = 파랑: 깊이로 잡은 다리 / 빨강: " + OPT("label", "사진 윤곽으로 고친 다리"), font=F, fill=(255, 255, 255))
Image.fromarray(np.vstack([np.asarray(hd)] + rows)).save(out, quality=90); print(out, ks)
