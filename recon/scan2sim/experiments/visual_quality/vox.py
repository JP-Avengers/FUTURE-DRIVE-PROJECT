"""시험: 메쉬 칸 크기를 줄이면 물체 모양이 나아지나. python vox.py <작업> <칸 m> <출력 폴더>"""
import sys, os, json, time, shutil, numpy as np, open3d as o3d, vtc
from scan2sim import stray_mesh
job, vox, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
os.makedirs(out, exist_ok=True); t = time.time()
meta = stray_mesh.build(os.path.join(job, "input_map"), out, voxel=vox, sdf_trunc_voxels=int(sys.argv[4]) if len(sys.argv) > 4 else 4, log=lambda s: None, capture=None)
print("칸", vox, "삼각형", meta["triangles"], "초", round(time.time() - t, 1), "보정", meta["pose_fix"]["name"], meta["pose_fix"].get("applied"))
