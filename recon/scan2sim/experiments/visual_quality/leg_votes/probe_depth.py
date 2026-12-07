"""재기: 원본 LiDAR 점(투표에 쓴 프레임들의 깊이 그림을 펴서)이 다리 토막 자리 1 cm 칸에 떨어지는 수 vs 범위 안 아무 칸(바닥 · 좌석 근처 제외).
python probe_depth.py <작업> <vt 출력> <dump> <의자 번호>"""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from scipy.spatial import cKDTree
from leg_votes import load_mesh
job, src, dump, cid = sys.argv[1:5]; cid = int(cid)
ch = [c for c in json.load(open(os.path.join(dump, "chairs.json"), encoding="utf-8")) if c["id"] == cid][0]; V = np.load(os.path.join(dump, f"chair{cid}", "vote.npz"))
M = load_mesh(job, src); c = M["c"]; lo, hi = np.array(ch["box_min"]), np.array(ch["box_max"]); zf = M["zf"]
mid = lambda P: P[(P[:, :2] >= lo[:2]).all(1) & (P[:, :2] <= hi[:2]).all(1) & (P[:, 2] > zf + 0.08) & (P[:, 2] < hi[2] - 0.08)]
leg = mid(c); P = V["P"]; dc = V["dcount"]; T = cKDTree(P); _, li = T.query(leg); band = np.flatnonzero((P[:, 2] > zf + 0.08) & (P[:, 2] < hi[2] - 0.08))
near = cKDTree(leg).query(P[band])[0] < 0.03; far = band[~near]; li = np.unique(li)
for name, idx in (("다리 토막 자리", li), ("아무 칸(다리 토막에서 3 cm 넘게)", far)):
    print(f"{name}: 칸 {len(idx)} · 점 있는 칸 {(dc[idx] > 0).mean():.2f} · 점 3개 넘는 칸 {(dc[idx] > 3).mean():.2f}")
