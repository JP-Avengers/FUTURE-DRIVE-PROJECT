"""살펴보기: 투표 결과(vote.npz)를 기준별로 평면 · 옆 두 방향 그림 + 사진(줄 번호) 위에 겹쳐 봄.
python peek.py <작업> <dump/chairN> <비율> <방위 칸 수> <줄,줄,..|auto> <출력.jpg> [--mesh=<vt 출력>]   (auto = 투표에 쓴 사진 중 고르게 3장)
--mesh: 의자 둘레의 지금 메쉬 면 가운데를 초록 점으로 같이 겹침(자세가 맞는지 보기)."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views
os.environ.pop("S2S_FRAME_SHIFT", None)
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, d, ratio, nbmin, ks, out = a[:6]; ratio, nbmin = float(ratio), int(nbmin)
V = np.load(os.path.join(d, "vote.npz")); P = V["P"]; r = V["pos"] / np.maximum(V["seen"], 1); keep = (V["seen"] >= 6) & (r >= ratio) & (V["nbins"] >= nbmin); Q = P[keep]
fr_ = V["frames"]; ks = [int(fr_[i]) for i in np.linspace(0, len(fr_) - 1, 3).round().astype(int)] if ks == "auto" else [int(x) for x in ks.split(",")]
lo, hi = P.min(0), P.max(0); S = 400
def view(a, b):
    img = np.full((int((hi[b] - lo[b]) * S) + 20, int((hi[a] - lo[a]) * S) + 20, 3), 255, np.uint8)
    for p in Q: cv2.circle(img, (10 + int((p[a] - lo[a]) * S), img.shape[0] - 10 - int((p[b] - lo[b]) * S)), 2, (0, 0, 200), -1)
    return img
vs = [view(0, 1), view(0, 2), view(1, 2)]; h = max(v.shape[0] for v in vs); top = np.hstack([np.vstack([v, np.full((h - v.shape[0], v.shape[1], 3), 230, np.uint8)]) for v in vs])
cam = vtc.cameras(job); VS = views.load(job, cam); fr = vtc.read_frames_exact(VS["video"], [k + views.VSHIFT for k in ks]); ph = []
mesh = next((x[7:] for x in sys.argv if x.startswith("--mesh=")), None); MP = np.zeros((0, 3))
if mesh:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from leg_votes import load_mesh
    M = load_mesh(job, mesh); c = M["c"]; MP = c[(c >= lo - 0.1).all(1) & (c <= hi + 0.1).all(1)][::3]
for k in ks:
    im = cv2.cvtColor(fr[k + views.VSHIFT], cv2.COLOR_RGB2BGR).copy()
    for pts, col, rad in ((MP, (0, 200, 0), 2), (Q, (0, 0, 255), 4)):
        if not len(pts): continue
        u, v, z = views.project(VS, k, pts)
        for x_, y_ in zip(u, v):
            if 0 <= x_ < im.shape[1] and 0 <= y_ < im.shape[0]: cv2.circle(im, (int(x_), int(y_)), rad, col, -1)
    cv2.putText(im, str(k), (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 2, (255, 255, 255), 4); ph.append(cv2.resize(im, (640, 480)))
bot = np.hstack(ph); W = max(top.shape[1], bot.shape[1]); pad = lambda x: np.hstack([x, np.full((x.shape[0], W - x.shape[1], 3), 230, np.uint8)])
cv2.imwrite(out, np.vstack([pad(top), pad(bot)])); print(out, keep.sum())
