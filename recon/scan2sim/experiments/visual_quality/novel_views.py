"""촬영 자리가 아닌 곳에서 본 3D 그림으로 vt 출력 여러 개를 견줌(브라우저 3D 보기 대신) — 방 가운데 · 높은 곳 · 넓은 화각.
python novel_views.py <작업> <그림.jpg> "제목|설명=<vt 출력>" "제목|설명=<vt 출력>" ... [--w=640] [--fov=80]
사용자가 3D 로 보고 "지금기본이 제일 나은데?" — 촬영 자리 몇 곳의 멈춘 그림만으로 판단하지 말 것(메모리 judge-visuals-in-3d)."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, cmpv
from PIL import Image, ImageDraw, ImageFont
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, png, specs = a[0], a[1], a[2:]
W = int(next((x[4:] for x in sys.argv if x.startswith("--w=")), 640)); H = W * 2 // 3; FOV = float(next((x[6:] for x in sys.argv if x.startswith("--fov=")), 80))
F = lambda n: ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", n)
def head(t, s):
    c = Image.new("RGB", (W, 60), (20, 20, 20)); g = ImageDraw.Draw(c); g.text((10, 3), t, font=F(22), fill=(255, 255, 255)); g.text((10, 34), s, font=F(14), fill=(255, 220, 120)); return np.asarray(c)
def look(eye, tgt):
    z = np.asarray(tgt, float) - eye; z /= np.linalg.norm(z); x = np.cross(z, [0, 0, 1.0]); x /= np.linalg.norm(x); y = np.cross(z, x)
    T = np.eye(4); T[:3, :3] = np.c_[x, y, z]; T[:3, 3] = eye; return T
G = vtc.read_prims(vtc.usd_path(job)); V = G["Visual"][0]
lo, hi = np.percentile(V[:, :2], 3, 0), np.percentile(V[:, :2], 97, 0); c = (lo + hi) / 2; ext = (hi - lo) / 2; zc = float(np.percentile(V[:, 2], 99))
views = []
for ang in (0, 90, 180, 270):                                                                           # 방 가운데 1.6 m 에서 네 방향, 조금 위로(벽 + 천장)
    d = np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))]); e = np.r_[c, 1.6]; views.append((f"가운데 {ang}°", look(e, np.r_[c + d * 3, 2.3])))
for sx, sy in ((-1, -1), (1, 1)):                                                                        # 높은 곳(천장 30 cm 아래)에서 맞은편 모서리로, 아래로(바닥 + 벽)
    e = np.r_[c + np.array([sx, sy]) * ext * 0.6, zc - 0.3]; views.append((f"높은 곳 {'+' if sx > 0 else '-'}", look(e, np.r_[c - np.array([sx, sy]) * ext * 0.8, 0.6])))
views.append(("천장 올려다봄", look(np.r_[c, 1.5], np.r_[c + np.array([0.6, 0.0]), 3.5])))
fx = W / 2 / np.tan(np.radians(FOV / 2)); K = (W, H, fx, fx, W / 2, H / 2)
cols = []
for sp in specs:
    ttl, out = sp.split("="); t1, t2 = (ttl.split("|") + [""])[:2]; _, _, sc = cmpv.scenes(job, out); col = [head(t1, t2)]
    for name, T in views:
        im = cv2.resize(sc.view(T, (W, H, fx, fx, W / 2, H / 2), (W * 2, H * 2))[0], (W, H), interpolation=cv2.INTER_AREA)
        col.append(im)
    cols.append(col); print("그림 칸", t1, flush=True)
img = np.hstack([np.vstack([np.pad(x, ((0, 4), (0, 4), (0, 0)), constant_values=255) for x in col]) for col in cols])
cv2.imwrite(png, img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88]); print("그림", png, "· 보는 자리", [n for n, _ in views])
