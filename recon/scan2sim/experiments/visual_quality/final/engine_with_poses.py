"""엔진을 그대로 돌리되, 메쉬를 만들 때 주어진 자세(맵 좌표, 키프레임 시각 순서)를 씀.  python engine_with_poses.py <zip> <out> <poses.npy> <times.npy>"""
import sys, numpy as np
import os; sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..")))
from scan2sim import stray_mesh
z, out, P, T = sys.argv[1], sys.argv[2], np.load(sys.argv[3]), np.load(sys.argv[4])
orig = stray_mesh.build; fixed = {round(float(t), 6): M for t, M in zip(T, P)}
def build(map_root, build_dir, *a, **k):
    k["pose_fix"] = lambda times, poses: (np.array([fixed[round(float(t), 6)] for t in times]), dict(method="given", applied=True, status="applied", steps=[]))
    return orig(map_root, build_dir, *a, **k)
stray_mesh.build = build
from scan2sim.__main__ import main
sys.argv = ["scan2sim", z, "--out", out, "--label", "lab 12min + pose fix"]; main()
