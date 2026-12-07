"""전후 그림 (한글 라벨): 실제 사진 | ① | ② ...   python cmp_ko.py <작업> <그림> <키프레임,키프레임> <출력>::<제목>::<설명> [<출력>::<제목>::<설명> ...] [--w=560] [--ss=3] [--nophoto=키프레임,..] [--foot=맨 아래 한 줄]
제목은 '① 지금' 처럼 번호를 붙이고, 설명에는 무엇을 적용했고 무엇이 달라졌는지 적는다. --nophoto: 사람이 찍힌 장은 사진 칸을 비움."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt, cmpv
from PIL import Image, ImageDraw, ImageFont
opt = lambda n, d: next((a[len(n) + 3:] for a in sys.argv if a.startswith(f"--{n}=")), d); W = int(opt("w", 560)); H = W * 3 // 4; SS = int(opt("ss", 3)); nop = [int(x) for x in opt("nophoto", "").split(",") if x]
args = [a for a in sys.argv[1:] if not a.startswith("--")]; job, png, ks = args[0], args[1], [int(x) for x in args[2].split(",")]; items = [a.split("::") for a in args[3:]]
F = lambda n: ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", n); cam = vtc.cameras(job); fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks if k not in nop])
def head(title, sub):
    c = Image.new("RGB", (W, 66), (20, 20, 20)); g = ImageDraw.Draw(c); g.text((10, 4), title, font=F(24), fill=(255, 255, 255)); g.text((10, 38), sub, font=F(15), fill=(255, 220, 120)); return np.asarray(c)
cols = [[head("실제 사진", "촬영한 영상의 한 장")] + [cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA) if k not in nop else np.full((H, W, 3), 60, np.uint8) for k in ks]]
for o, title, sub in items:
    sc = cmpv.scenes(job, o)[2]; cols.append([head(title, sub)] + [cv2.resize(sc.view(cam["T"][k], cam["K"], (W * SS, H * SS))[0], (W, H), interpolation=cv2.INTER_AREA) for k in ks])
sep = lambda hh: np.full((hh, 6, 3), 255, np.uint8); rows = [np.hstack([x for c in cols for x in (c[r], sep(c[r].shape[0]))][:-1]) for r in range(len(ks) + 1)]; out = np.vstack(rows)
if opt("foot", ""):
    f = Image.new("RGB", (out.shape[1], 40), (20, 20, 20)); ImageDraw.Draw(f).text((10, 8), opt("foot", ""), font=F(16), fill=(255, 255, 255)); out = np.vstack([out, np.asarray(f)])
Image.fromarray(out).save(png, quality=88); print("그림", png, out.shape)
