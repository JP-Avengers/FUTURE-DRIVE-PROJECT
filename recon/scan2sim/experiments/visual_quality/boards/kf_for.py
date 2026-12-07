"""어떤 점을 정면에서 가까이 보는 키프레임 (사람이 찍힌 구간 제외).  python kf_for.py <작업> x,y,z nx,ny [거리=2.2]"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, vtc
cam = vtc.cameras(sys.argv[1]); mu = np.array([float(x) for x in sys.argv[2].split(",")]); nf = np.array([float(x) for x in sys.argv[3].split(",")] + [0.0]); nf /= np.linalg.norm(nf); D = float(sys.argv[4]) if len(sys.argv) > 4 else 2.2
T = cam["T"]; cen = T[:, :3, 3]; fwd = T[:, :3, 2]; dv = mu - cen; dist = np.linalg.norm(dv, axis=1); look = (dv * fwd).sum(1) / dist; front = -(dv @ nf) / dist
sc = np.where((dist > 1.0) & (dist < 3.5) & (look > 0.85) & (front > 0.3), look + front - 0.2 * np.abs(dist - D), -9); bad = lambda k: any(abs(k - b) < 40 for b in (0, 67, 141, 1450, 1776, 1920)); out = []
for k in np.argsort(-sc):
    if sc[k] > -9 and not bad(int(k)) and all(abs(int(k) - o) > 60 for o in out): out.append(int(k))
    if len(out) == 3: break
print(*out)
