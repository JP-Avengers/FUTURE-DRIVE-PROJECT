"""시험: 한 구간(한 번 지나간 것)만으로 메쉬를 만들면 물체가 또렷한가 — 물체가 뭉개지는 원인이 '여러 번 지나가며 어긋나 겹친 것'인지 '깊이 해상도'인지 가름.
python onepass.py <작업> <k0> <k1> <출력 폴더> [칸]"""
import sys, os, json, shutil, numpy as np, vtc
from scan2sim import stray_mesh, stray_quality, stray_fix
job, k0, k1, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]; vox = float(sys.argv[5]) if len(sys.argv) > 5 else 0.02
mp, bd = os.path.join(job, "input_map"), os.path.join(job, "build")
fr = stray_mesh.read_map(mp); info, _ = stray_quality._pose_fix(mp, bd)
P = stray_fix.apply_fix(fr["times"], fr["poses"], info) if info else fr["poses"]
sub = os.path.join(out, "map"); kf = os.path.join(sub, "keyframes")
for d in ("rgb", "depth", "calib"): os.makedirs(os.path.join(kf, d), exist_ok=True)
lines = [l for l in open(os.path.join(mp, "trajectory_camera_optical.txt"), encoding="utf-8")]
keep = set(fr["ids"][k0:k1]); outl = []
for l in lines:
    if l.startswith("#") or not l.strip(): outl.append(l); continue
    i = int(float(l.split()[8]))
    if i in keep:
        outl.append(l)
        for d, e in (("rgb", "jpg"), ("depth", "png"), ("calib", "yaml")): shutil.copy(os.path.join(mp, "keyframes", d, f"{i}.{e}"), os.path.join(kf, d, f"{i}.{e}"))
open(os.path.join(sub, "trajectory_camera_optical.txt"), "w", encoding="utf-8").write("".join(outl))
fixed = {round(float(t), 6): T for t, T in zip(fr["times"], P)}
def pf(times, poses): return np.array([fixed[round(float(t), 6)] for t in times]), dict(method="given", applied=True, status="applied", steps=[])
meta = stray_mesh.build(sub, os.path.join(out, "build"), voxel=vox, log=lambda s: None, pose_fix=pf, capture=None)
print("키프레임", k0, k1, "시간", round(fr["times"][k1 - 1] - fr["times"][k0], 1), "초 · 삼각형", meta["triangles"])
