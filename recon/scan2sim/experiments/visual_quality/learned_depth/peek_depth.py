"""살펴보기: 같은 사진에서 실제 사진 | LiDAR 깊이(256×192) | 모델 깊이(LiDAR 에 맞춘 것)를 나란히, 의자 둘레를 확대.  python peek_depth.py <작업> <출력.jpg> <영상 줄 번호,...> [x0,y0,x1,y1 (0~1)]"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views, ld_common as L
from PIL import Image, ImageDraw, ImageFont
os.environ.pop("S2S_FRAME_SHIFT", None)
job, out, rows = sys.argv[1], sys.argv[2], [int(x) for x in sys.argv[3].split(",")]; box = [float(x) for x in sys.argv[4].split(",")] if len(sys.argv) > 4 else [0, 0, 1, 1]
cam = vtc.cameras(job); VS = views.load(job, cam); fr = vtc.read_frames_exact(VS["video"], [r + views.VSHIFT for r in rows]); dev, cm = L.compile_models(("NPU",))[0]; F = ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", 20); tiles = []
def cmap(D, lo, hi): c = cv2.applyColorMap(np.clip((D - lo) / (hi - lo) * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO); c[D <= 0] = 0; return c
for r in rows:
    rgb = fr[r + views.VSHIFT]; pred = cm(L.prep(rgb))[0].squeeze(); lid = vtc.read_depth(VS["depth"].format(r)); cf = cv2.imread(VS["conf"].format(r), cv2.IMREAD_UNCHANGED)
    D, (a, b, n, rel) = L.align(pred, lid, cf); lo, hi = np.percentile(lid[lid > 0], [2, 98])
    big = lambda im: cv2.resize(im, (1920, 1440), interpolation=cv2.INTER_NEAREST); x0, y0, x1, y1 = int(box[0] * 1920), int(box[1] * 1440), int(box[2] * 1920), int(box[3] * 1440)
    row = [cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), big(cmap(lid, lo, hi)), big(cmap(D, lo, hi))]; t = np.hstack([cv2.resize(q[y0:y1, x0:x1], None, fx=380 / (y1 - y0), fy=380 / (y1 - y0)) for q in row])
    p = Image.fromarray(cv2.cvtColor(t, cv2.COLOR_BGR2RGB)); ImageDraw.Draw(p).text((6, 4), f"줄 {r} · 맞춤 오차 {100 * rel:.1f}% ({n}화소)", font=F, fill=(255, 255, 0)); tiles.append(np.asarray(p))
hd = Image.new("RGB", (tiles[0].shape[1], 36), (20, 20, 20)); ImageDraw.Draw(hd).text((8, 6), "실제 사진 | LiDAR 깊이(지금 엔진이 쓰는 것, 256×192) | 사진으로 만든 깊이(모델 → LiDAR 에 맞춤, 700×518)   색 = 거리", font=F, fill=(255, 255, 255))
Image.fromarray(np.vstack([np.asarray(hd)] + tiles)).save(out, quality=88); print(out)
