"""살펴보기: depth_legs.py 의 남은 칸(회색) · 다리 중심선(빨강)을 위 · 앞 · 옆 그림 + 사진 3장 위에 겹침.
python peek_dl.py <작업> <dump/chairN> <출력.jpg> [줄,줄,줄]"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views
os.environ.pop("S2S_FRAME_SHIFT", None)
job, d, out = sys.argv[1:4]; D = np.load(os.path.join(d, "depth_legs.npz")); K = D["keep_pts"]; L = D["lines"]; fr_ = D["frames"]
ks = [int(x) for x in sys.argv[4].split(",")] if len(sys.argv) > 4 else [int(fr_[i]) for i in np.linspace(0, len(fr_) - 1, 3).round().astype(int)]
lo, hi = K.min(0) - 0.02, K.max(0) + 0.02; S = 500
def view(a, b):
    img = np.full((int((hi[b] - lo[b]) * S) + 20, int((hi[a] - lo[a]) * S) + 20, 3), 255, np.uint8); P = lambda p: (10 + int((p[a] - lo[a]) * S), img.shape[0] - 10 - int((p[b] - lo[b]) * S))
    for p in K: cv2.circle(img, P(p), 2, (170, 170, 170), -1)
    for j in np.unique(L[:, 3]) if len(L) else []:
        q = L[L[:, 3] == j, :3]
        for x, y in zip(q[:-1], q[1:]): cv2.line(img, P(x), P(y), (0, 0, 230), 3)
    return img
vs = [view(0, 1), view(0, 2), view(1, 2)]; h = max(v.shape[0] for v in vs); top = np.hstack([np.vstack([v, np.full((h - v.shape[0], v.shape[1], 3), 230, np.uint8)]) for v in vs])
cam = vtc.cameras(job); VS = views.load(job, cam); fr = vtc.read_frames_exact(VS["video"], [k + views.VSHIFT for k in ks]); ph = []
for k in ks:
    im = cv2.cvtColor(fr[k + views.VSHIFT], cv2.COLOR_RGB2BGR).copy()
    for j in np.unique(L[:, 3]) if len(L) else []:
        u, v, z = views.project(VS, k, L[L[:, 3] == j, :3])
        for x0, y0, x1, y1 in zip(u[:-1], v[:-1], u[1:], v[1:]): cv2.line(im, (int(x0), int(y0)), (int(x1), int(y1)), (0, 0, 255), 5)
    cv2.putText(im, str(k), (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 2, (255, 255, 255), 4); ph.append(cv2.resize(im, (640, 480)))
bot = np.hstack(ph); W = max(top.shape[1], bot.shape[1]); pad = lambda x: np.hstack([x, np.full((x.shape[0], W - x.shape[1], 3), 230, np.uint8)])
cv2.imwrite(out, np.vstack([pad(top), pad(bot)])); print(out)
