"""촬영자가 서지 않았던 자리에서 본 그림: 3D 로 돌려 볼 때 보이는 것(가구의 뒤 · 옆 · 위)을 미리 보기 위한 것.  python orbit_views.py <작업> <vt 출력> <그림> <x,y[,반지름[,높이]]> [...]
자리마다 그 점을 둘레 6 방향에서(기본 반지름 1.6 m, 눈높이 1.5 m) 내려다봄. 실제 사진에는 없는 시점이라 견줄 사진은 없다."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, cmpv
job, out, png = sys.argv[1:4]; G, _, sc = cmpv.scenes(job, out); cam = vtc.cameras(job); W, H = 520, 390; up = np.array([0, 0, 1.0]); rows = []
for spec in sys.argv[4:]:
    q = [float(x) for x in spec.split(",")]; c = np.array([q[0], q[1], 0.6]); R, HT = (q[2] if len(q) > 2 else 1.6), (q[3] if len(q) > 3 else 1.5); tiles = []
    for a in np.arange(6) * np.pi / 3:
        o = np.array([c[0] + R * np.cos(a), c[1] + R * np.sin(a), HT]); f = c - o; f /= np.linalg.norm(f); rt = np.cross(f, up); rt /= np.linalg.norm(rt); P = np.eye(4); P[:3, 0], P[:3, 1], P[:3, 2], P[:3, 3] = rt, np.cross(f, rt), f, o
        tiles.append(cv2.resize(sc.view(P, cam["K"], (W * 2, H * 2))[0], (W, H), interpolation=cv2.INTER_AREA))
    rows += [np.hstack(tiles[:3]), np.hstack(tiles[3:])]
cv2.imwrite(png, np.vstack(rows)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88]); print("그림", png)
