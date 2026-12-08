"""사이트 결과 vs 우리 후보정 vs 실제 사진: 실제 사진 | ① 사이트에 올렸을 때 그대로(엔진 USD) | ② 후보정 최종.
python cmp_site.py <사이트 작업> <후보정 작업> <후보정 vt 출력> <그림> <후보정 작업의 키프레임,...> [--w=560] [--before=<vt 출력> --h1=제목 --h2=제목]
--before 를 주면 ① 칸이 사이트 결과 대신 그 vt 출력(같은 후보정 작업)이 됨 — 한 단계의 전후 비교용.
사이트 작업과 후보정 작업은 다를 수 있음(연구실 · 강의실은 카메라 자세를 바로잡아 엔진을 다시 돌림) → 같은 영상 줄을 쓰는 키프레임을 사이트 작업에서 찾아 그 작업의 자세로 그림."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, vt, cmpv
from PIL import Image, ImageDraw, ImageFont
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; sjob, fjob, fout, png, ks = a[0], a[1], a[2], a[3], [int(x) for x in a[4].split(",")]; W = int(next((x[4:] for x in sys.argv if x.startswith("--w=")), 560)); H = W * 3 // 4
cs, cf = vtc.cameras(sjob), vtc.cameras(fjob); Gs = vtc.read_prims(vtc.usd_path(sjob)); site = vtc.Scene(vtc.base_parts(Gs)); _, _, fin = cmpv.scenes(fjob, fout)
rows = [int(cf["row"][k]) for k in ks]; fr = vt.read_frames(cf["video"], rows); rs = np.asarray(cs["row"]).astype(int)
F = lambda n: ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", n)
def head(t, s):
    c = Image.new("RGB", (W, 66), (20, 20, 20)); g = ImageDraw.Draw(c); g.text((10, 4), t, font=F(24), fill=(255, 255, 255)); g.text((10, 38), s, font=F(15), fill=(255, 220, 120)); return np.asarray(c)
BEF = next((x[9:] for x in sys.argv if x.startswith("--before=")), None); O = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
if BEF: _, _, site = cmpv.scenes(fjob, BEF)
cols = [[head("실제 사진", "촬영한 영상의 한 장")], [head(*O("h1", "① 사이트에 올렸을 때|엔진 결과 그대로 (후보정 전)").split("|"))], [head(*O("h2", "② 후보정 최종|자세 바로잡기 · 판 · 책장 · 책상 · 다리 등").split("|"))]]
for k, r in zip(ks, rows):
    cols[0].append(cv2.resize(fr[r], (W, H), interpolation=cv2.INTER_AREA) if r in fr else np.full((H, W, 3), 60, np.uint8))
    j = int(np.argmin(np.abs(rs - r))); cols[1].append(cv2.resize((site.view(cf["T"][k], cf["K"], (W * 2, H * 2)) if BEF else site.view(cs["T"][j], cs["K"], (W * 2, H * 2)))[0], (W, H), interpolation=cv2.INTER_AREA))
    cols[2].append(cv2.resize(fin.view(cf["T"][k], cf["K"], (W * 2, H * 2))[0], (W, H), interpolation=cv2.INTER_AREA))
img = np.hstack([np.vstack([np.pad(x, ((0, 4), (0, 4), (0, 0)), constant_values=255) for x in c]) for c in cols]); cv2.imwrite(png, img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88]); print("그림", png)
