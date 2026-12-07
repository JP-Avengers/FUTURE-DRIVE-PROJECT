"""살펴보기: 투표 비율(막대 위 / 보인)을 위 · 앞 · 옆에서 본 최댓값 그림(밝을수록 높음). 다리가 선으로 보이면 표가 다리를 가리키는 것.
python mip.py <dump/chairN> <출력.jpg> [--minseen=6]"""
import sys, os
import numpy as np, cv2
d, out = sys.argv[1:3]; ms = int(next((a[10:] for a in sys.argv if a.startswith("--minseen=")), 6))
V = np.load(os.path.join(d, "vote.npz")); sh = tuple(V["shape"]); r = (V["pos"] / np.maximum(V["seen"], 1)) * (V["seen"] >= ms); R = r.reshape(sh)
dc = (V["dcount"] > 0).reshape(sh).astype(float)
def img(a, flipz):
    m = R.max(axis=a); dm = dc.max(axis=a); m = m.T if a != 2 else m.T; dm = dm.T
    if flipz: m, dm = m[::-1], dm[::-1]
    g = cv2.applyColorMap((np.clip(m, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_INFERNO); g[dm > 0] = (g[dm > 0] * 0.5 + np.array([255, 255, 0]) * 0.5).astype(np.uint8)
    return cv2.resize(g, None, fx=6, fy=6, interpolation=cv2.INTER_NEAREST)
ims = [img(2, False), img(1, True), img(0, True)]; h = max(i.shape[0] for i in ims)
cv2.imwrite(out, np.hstack([np.vstack([i, np.zeros((h - i.shape[0], i.shape[1], 3), np.uint8)]) for i in ims])); print(out)
