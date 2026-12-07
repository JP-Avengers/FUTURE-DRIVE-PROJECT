"""재기: 의자가 화면에 들어온 프레임 전부(구간 안 · 촬영 전체)의 원본 LiDAR 점으로, 다리 토막 자리 vs 아무 칸의 '점 있는 칸' 비율.
python probe_depth2.py <작업> <vt 출력> <dump> <의자 번호>"""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, vtc, views
from scipy.spatial import cKDTree
from leg_votes import load_mesh, corners, DMIN, DMAX, VW, VH, WIN_S
os.environ.pop("S2S_FRAME_SHIFT", None)
job, src, dump, cid = sys.argv[1:5]; cid = int(cid)
ch = [c for c in json.load(open(os.path.join(dump, "chairs.json"), encoding="utf-8")) if c["id"] == cid][0]; V = np.load(os.path.join(dump, f"chair{cid}", "vote.npz"))
M = load_mesh(job, src); c = M["c"]; lo, hi = np.array(ch["box_min"]), np.array(ch["box_max"]); zf = M["zf"]; ctr = np.array(ch["center"])
cam = vtc.cameras(job); VS = views.load(job, cam); ok = []
for i in range(1, VS["n"], 2):
    if not os.path.exists(VS["depth"].format(i)): continue
    L = np.linalg.norm(ctr - VS["T"][i][:3, 3])
    if not (DMIN < L < DMAX): continue
    u, v, z = views.project(VS, i, ctr[None]); ok.append(i) if (z[0] > 0.2 and 0 < u[0] < VW and 0 < v[0] < VH) else None
t = VS["t"]; win = [i for i in ok if abs(t[i] - t[V["frames"][0]]) <= WIN_S]
P = V["P"]; band = np.flatnonzero((P[:, 2] > zf + 0.08) & (P[:, 2] < hi[2] - 0.08)); Pb = P[band]
leg = c[(c[:, :2] >= lo[:2]).all(1) & (c[:, :2] <= hi[:2]).all(1) & (c[:, 2] > zf + 0.08) & (c[:, 2] < hi[2] - 0.08)]
near = cKDTree(leg).query(Pb)[0]; isleg = near < 0.01; isfar = near > 0.03; TB = cKDTree(Pb)
def count(frames):
    n = np.zeros(len(Pb), np.int32)
    for i in frames:
        D = vtc.read_depth(VS["depth"].format(i)); s = D.shape[1] / VW; fx, fy, cx, cy = VS["K"][i] * s; T = VS["T"][i]
        cf = vtc.cv2.imread(VS["conf"].format(i), vtc.cv2.IMREAD_UNCHANGED); jj, ii = np.nonzero((D > 0) & (cf >= 1) if cf is not None else D > 0); dz = D[jj, ii]
        Q = np.c_[(ii - cx) * dz / fx, (jj - cy) * dz / fy, dz] @ T[:3, :3].T + T[:3, 3]; Q = Q[(Q >= lo).all(1) & (Q <= hi).all(1)]
        if len(Q): d_, k_ = TB.query(Q, distance_upper_bound=0.01); np.add.at(n, k_[np.isfinite(d_)], 1)
    return n
for name, fr in (("구간 안(40초)", win), ("촬영 전체", ok)):
    n = count(fr); print(f"{name} 프레임 {len(fr)}장: 다리 칸 {isleg.sum()} 중 점 있음 {(n[isleg] > 0).mean():.2f} · 5개 넘음 {(n[isleg] > 5).mean():.2f}  /  아무 칸 {isfar.sum()} 중 점 있음 {(n[isfar] > 0).mean():.2f} · 5개 넘음 {(n[isfar] > 5).mean():.3f}")
