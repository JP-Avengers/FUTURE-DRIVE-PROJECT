import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_run as pr, pf_refine as rf, pf_feat as ff
from scipy.spatial.transform import Rotation as Rot
d = s2c.load(sys.argv[1]); t = d["t"]; Dall = None; K = d["K"]; N = len(t); P = d["P_raw"]; od = d["odometry"]
print("odometry rows", len(od), "frame col head", od[:3, 1], "keyframe ids", d["fr"]["ids"][:5], "rows", d["row"][:5], "t-od", (t[:5] - od[d["row"][:5], 0]))
ks = list(range(int(sys.argv[2]), int(sys.argv[3]), 3)); gap = 2; deltas = (-2, -1, 0, 1, 2)
rows = sorted(set(int(d["row"][k + g]) + dl for k in ks for g in (0, gap) for dl in deltas)); fr = s2c.read_frames(d["video"], rows); sift = cv2.SIFT_create(nfeatures=1500, contrastThreshold=0.03)
def feats(k, dl):
    f = fr[int(d["row"][k]) + dl]; g = cv2.cvtColor(cv2.resize(f, (960, 720), interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2GRAY); kp, des = sift.detectAndCompute(g, None)
    xy = np.array([p.pt for p in kp], np.float32); D = s2c.depth(d, k); s = 256 / 960; ud, vd = (xy[:, 0] + .5) * s - .5, (xy[:, 1] + .5) * s - .5
    u0, v0 = np.clip(np.floor(ud).astype(int), 0, 254), np.clip(np.floor(vd).astype(int), 0, 190); a, b = ud - u0, vd - v0
    q = np.stack([D[v0, u0], D[v0, u0 + 1], D[v0 + 1, u0], D[v0 + 1, u0 + 1]], 1); z = q[:, 0] * (1 - a) * (1 - b) + q[:, 1] * a * (1 - b) + q[:, 2] * (1 - a) * b + q[:, 3] * a * b
    keep = (q > 0.2).all(1) & (q.max(1) - q.min(1) < 0.02 + 0.04 * z); fx, fy, cx, cy = d["Kfull"][k] * 0.5
    X = np.stack([(xy[:, 0] - cx) / fx * z, (xy[:, 1] - cy) / fy * z, z], 1).astype(np.float32); des = np.sqrt(des / (np.abs(des).sum(1, keepdims=True) + 1e-7))
    return dict(xy=xy[keep], X=X[keep], des=np.clip(np.round(des * 512), 0, 255).astype(np.uint8)[keep], sz=np.array([p.size for p in kp], np.float32)[keep])
res = {dl: [] for dl in deltas}; rng = np.random.default_rng(0)
for k in ks:
    T0 = pp.se3_inv(P[k]) @ P[k + gap]
    for dl in deltas:
        fa, fb = feats(k, dl), feats(k + gap, dl)
        if len(fa["xy"]) < 80 or len(fb["xy"]) < 80: continue
        ia, ib = pp.match_guided(fa, fb, T0, gate=0.25); 
        if len(ia) < 30: continue
        T, inl = pp.ransac(fb["X"][ib], fa["X"][ia], rng=rng)
        if T is None or inl.sum() < 30: continue
        fi = dict(xy=fa["xy"][ia][inl].astype(float), X=fa["X"][ia][inl].astype(float)); fj = dict(xy=fb["xy"][ib][inl].astype(float), X=fb["X"][ib][inl].astype(float))
        T2, H, st = rf.refine(T, fi, fj, d["Kfull"][k] * 0.5, d["Kfull"][k + gap] * 0.5, s2c.depth(d, k), s2c.depth(d, k + gap), K, use_dense=False, max_move=(0.5, 20.0))
        if T2 is None: continue
        dT = np.linalg.inv(T0) @ T2; res[dl].append((np.linalg.norm(dT[:3, 3]) * 100, np.degrees(np.linalg.norm(Rot.from_matrix(dT[:3, :3]).as_rotvec())), st["feat_px"]))
for dl in deltas:
    v = np.array(res[dl]); print(f"video frame offset {dl:+d}: n {len(v)}  deviation from ARKit cm {np.median(v[:, 0]):.2f}  deg {np.median(v[:, 1]):.2f}  reproj px {np.median(v[:, 2]):.2f}")
