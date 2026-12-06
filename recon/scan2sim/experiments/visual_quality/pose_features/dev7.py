import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_run as pr
d = s2c.load(s2c.LAB); t = d["t"] - d["t"][0]; N = len(t); R = pickle.load(open("pairs_lab_v1.pkl", "rb")); B = 60; nb = 12
np.set_printoptions(linewidth=250, precision=1, suppress=True)
C = np.zeros((nb, nb), int); A = np.zeros((nb, nb), int); G = np.zeros((nb, nb), int)
for r in R:
    a, b = int(t[r["i"]] // B), int(t[r["j"]] // B); C[a, b] += 1; A[a, b] += r.get("ninl", 0) >= 12; G[a, b] += pr.accept(r, pr.CRIT)
print("candidates by block"); print(C); print("ninl>=12"); print(A)
# contact sheet: one keyframe every ~6 s
ks = [int(np.argmin(np.abs(t - x))) for x in np.arange(0, t[-1], 6.0)]; tiles = []
for k in ks:
    im = s2c.color_small(d, k)[:, :, ::-1].copy(); cv2.putText(im, f"{k} {t[k]:.0f}s", (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1); tiles.append(im)
while len(tiles) % 12: tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite("contact.jpg", np.vstack([np.hstack(tiles[a:a + 12]) for a in range(0, len(tiles), 12)]))
# top-down trajectory coloured by time
P = d["P_fix"]; c = P[:, :3, 3]; img = np.full((800, 800, 3), 255, np.uint8); mn = c[:, :2].min(0) - 0.5; sc = 780 / (c[:, :2].max(0) - mn + 0.5).max()
for k in range(N - 1):
    col = cv2.applyColorMap(np.uint8([[int(255 * t[k] / t[-1])]]), cv2.COLORMAP_JET)[0, 0].tolist(); p = ((c[k, :2] - mn) * sc).astype(int); q = ((c[k + 1, :2] - mn) * sc).astype(int); cv2.line(img, tuple(p.tolist()), tuple(q.tolist()), col, 1, cv2.LINE_AA)
    if k % 86 == 0: cv2.putText(img, f"{t[k]:.0f}", tuple(p.tolist()), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
cv2.imwrite("traj.png", img); print("z range by block", [(round(float(c[(t // B) == b, 2].min()), 2), round(float(c[(t // B) == b, 2].max()), 2)) for b in range(nb)])
