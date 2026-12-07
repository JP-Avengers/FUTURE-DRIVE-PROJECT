"""어떤 점을 가까이서 화면 가운데로 보는 키프레임 (방향 무관, 사람이 찍힌 구간 제외, 서로 60장 넘게 떨어진 것).  python kf_any.py <작업> x,y,z [x,y,z ...] [--n=1] [--d=1.5]"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, vtc
opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v); NV, D = int(opt("n", 1)), float(opt("d", 1.5))
cam = vtc.cameras(sys.argv[1]); T = cam["T"]; cen = T[:, :3, 3]; fwd = T[:, :3, 2]; K = np.arange(len(T)); people = (K < 182) | ((K > 1410) & (K < 1490)) | ((K > 1700) & (K < 1816)) | ((K > 1880) & (K < 1960))
for a in [a for a in sys.argv[2:] if not a.startswith("--")]:
    mu = np.array([float(x) for x in a.split(",")]); dv = mu - cen; dist = np.linalg.norm(dv, axis=1); look = (dv * fwd).sum(1) / dist; sc = np.where((dist > 0.7) & (dist < 3.0) & (look > 0.93) & ~people, look - 0.15 * np.abs(dist - D), -9); out = []
    for k in np.argsort(-sc):
        if sc[k] > -9 and all(abs(int(k) - o) > 60 for o in out): out.append(int(k))
        if len(out) == NV: break
    print(a, *out)
