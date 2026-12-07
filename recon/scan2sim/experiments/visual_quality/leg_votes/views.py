"""영상의 모든 프레임에 자세 붙이기: 폰 원래 자세(odometry.csv, 프레임마다) × 키프레임에서 잰 보정(바로잡은 자세 · 원래 자세)을 시간으로 끼워 넣음.
키프레임에서는 바로잡은 자세와 똑같다. 사진은 깊이 · 자세보다 한 프레임 늦으므로(vision_depth · one_frame 결과) 줄 i 의 사진 = 영상 프레임 i + VSHIFT."""
import os, glob, csv
import numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp

VSHIFT = -1


def _src(job):
    mp = os.path.join(job, "input_map"); d = [os.path.dirname(p) for p in glob.glob(os.path.join(mp, "_unzip", "**", "odometry.csv"), recursive=True)]; return d[0]


def load(job, cam):
    """cam = vtc.cameras(job) (S2S_FRAME_SHIFT 없이). → dict(t, T(줄마다 씬 자세), K(줄마다 fx fy cx cy, 1920 폭), depth(경로 형식), kf_row)"""
    src = _src(job); rows = list(csv.reader(open(os.path.join(src, "odometry.csv"))))[1:]
    A = np.array([[float(x) if x.strip() else np.nan for x in r[:13]] for r in rows])
    t, pos, q, K = A[:, 0], A[:, 2:5], A[:, 5:9], A[:, 9:13]
    O = np.tile(np.eye(4), (len(A), 1, 1)); O[:, :3, :3] = Rot.from_quat(q).as_matrix(); O[:, :3, 3] = pos
    kr = np.asarray(cam["row"]).astype(int); C = cam["T"] @ np.linalg.inv(O[kr])     # 키프레임마다 보정(원래 → 씬)
    o = np.argsort(kr); kr, C = kr[o], C[o]; _, u = np.unique(kr, return_index=True); kr, C = kr[u], C[u]
    tk = t[kr]; tt = np.clip(t, tk[0], tk[-1])
    sl = Slerp(tk, Rot.from_matrix(C[:, :3, :3])); Rc = sl(tt).as_matrix(); tc = np.stack([np.interp(tt, tk, C[:, i, 3]) for i in range(3)], 1)
    Cf = np.tile(np.eye(4), (len(A), 1, 1)); Cf[:, :3, :3] = Rc; Cf[:, :3, 3] = tc
    return dict(t=t, T=Cf @ O, K=K, depth=os.path.join(src, "depth") + os.sep + "{:06d}.png", conf=os.path.join(src, "confidence") + os.sep + "{:06d}.png", video=os.path.join(src, "rgb.mp4"), kf_row=kr, n=len(A))


def project(VW_, i, P):
    """씬 점 → 줄 i 의 영상 화소(1920×1440), 깊이."""
    T = VW_["T"][i]; X = (P - T[:3, 3]) @ T[:3, :3]; fx, fy, cx, cy = VW_["K"][i]; z = X[:, 2]
    return fx * X[:, 0] / z + cx, fy * X[:, 1] / z + cy, z
