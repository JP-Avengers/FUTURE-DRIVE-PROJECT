"""살펴보기: 표를 받은 칸(기준 둘)을 실제 사진 위에 점으로.  python peek_votes.py <작업> <votes.npz> <출력.jpg> <score,minseen> <score,minseen> [프레임,...]"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views
from PIL import Image, ImageDraw, ImageFont
os.environ.pop("S2S_FRAME_SHIFT", None)
job, vp, out, A, B = sys.argv[1:6]; ks = [int(x) for x in sys.argv[6].split(",")] if len(sys.argv) > 6 else [38717, 2539, 2651, 38829]
d = np.load(vp); P, sc, seen, sp = d["P"], d["sc"], d["seen"], d["spread"]; sets = []
for q, col in ((A, (255, 140, 0)), (B, (255, 0, 255))):
    s_, m_ = q.split(","); sets.append((P[(sc >= float(s_)) & (seen >= int(m_)) & (sp >= 45)], col, q))
cam = vtc.cameras(job); VS = views.load(job, cam); fr = vtc.read_frames_exact(VS["video"], [k + views.VSHIFT for k in ks]); F = ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", 20); tiles = []
for k in ks:
    im = cv2.cvtColor(fr[k + views.VSHIFT], cv2.COLOR_RGB2BGR); row = [im.copy()]; allp = np.vstack([s[0] for s in sets if len(s[0])])
    u, v, z = views.project(VS, k, allp); x0, x1, y0, y1 = int(max(u.min() - 80, 0)), int(min(u.max() + 80, 1920)), int(max(v.min() - 80, 0)), int(min(v.max() + 80, 1440))
    for pts, col, q in sets:
        o = im.copy(); u, v, z = views.project(VS, k, pts)
        for a, b in zip(u[z > 0], v[z > 0]): cv2.circle(o, (int(a), int(b)), 3, col[::-1], -1)
        row.append(o)
    t = np.hstack([cv2.resize(r[y0:y1, x0:x1], None, fx=360 / (y1 - y0), fy=360 / (y1 - y0)) for r in row]); p = Image.fromarray(cv2.cvtColor(t, cv2.COLOR_BGR2RGB)); ImageDraw.Draw(p).text((6, 4), f"프레임 {k}", font=F, fill=(255, 255, 0)); tiles.append(np.asarray(p))
W = max(t.shape[1] for t in tiles); tiles = [np.hstack([t, np.full((t.shape[0], W - t.shape[1], 3), 255, np.uint8)]) for t in tiles]; hd = Image.new("RGB", (W, 36), (20, 20, 20))
ImageDraw.Draw(hd).text((8, 6), f"실제 사진 | 주황: 표 기준 {A} (칸 {len(sets[0][0])}) | 분홍: 표 기준 {B} (칸 {len(sets[1][0])})   — 기준 = 표 비율, 본 사진 수", font=F, fill=(255, 255, 255))
Image.fromarray(np.vstack([np.asarray(hd)] + tiles)).save(out, quality=88); print(out)
