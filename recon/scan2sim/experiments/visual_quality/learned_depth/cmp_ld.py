"""전후 그림: 실제 사진 | ① 지금 엔진 메쉬(LiDAR 로 합친 것, 손대기 전) | ② 사진으로 만든 깊이로 합친 메쉬(ld_fuse).  python cmp_ld.py <작업> <mesh_ld.ply> <출력.jpg> <키프레임,...> [--w=560]"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, open3d as o3d, vtc
from PIL import Image, ImageDraw, ImageFont
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, ply, out, ks = a[0], a[1], a[2], [int(x) for x in a[3].split(",")]; Wd = int(next((x[4:] for x in sys.argv if x.startswith("--w=")), 560)); Hd = Wd * 3 // 4
G = vtc.read_prims(vtc.usd_path(job)); cam = vtc.cameras(job); m = o3d.io.read_triangle_mesh(ply)
A = vtc.Scene(vtc.base_parts(G, ("Visual",))); B = vtc.Scene([(np.asarray(m.vertices), np.asarray(m.triangles), np.asarray(m.vertex_colors), None, -1)])
F1, F2 = ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", 24), ImageFont.truetype("C:/Windows/Fonts/malgun.ttf", 17); rows = []
for k in ks:
    photo = cv2.resize(cv2.cvtColor(cv2.imread(cam["color"][k]), cv2.COLOR_BGR2RGB), (Wd, Hd), interpolation=cv2.INTER_AREA)
    ims = [photo] + [cv2.resize(S.view(cam["T"][k], cam["K"], (Wd * 2, Hd * 2))[0], (Wd, Hd), interpolation=cv2.INTER_AREA) for S in (A, B)]; rows.append(np.hstack([np.pad(i, ((0, 0), (0, 4), (0, 0)), constant_values=255) for i in ims]))
hd = Image.new("RGB", (rows[0].shape[1], 64), (20, 20, 20)); d = ImageDraw.Draw(hd)
for x, t1, t2 in ((8, "실제 사진", "촬영한 영상의 한 장"), (Wd + 12, "① 지금 엔진 메쉬", "LiDAR 깊이(256×192)로 합친 것 · 손대기 전"), (2 * Wd + 16, "② 사진으로 만든 깊이로 합침", "깊이 모델(700×518) → LiDAR 에 맞춤 · 1 cm 칸")):
    d.text((x, 4), t1, font=F1, fill=(255, 255, 255)); d.text((x, 36), t2, font=F2, fill=(255, 220, 120))
Image.fromarray(np.vstack([np.asarray(hd)] + rows)).save(out, quality=88); print(out)
