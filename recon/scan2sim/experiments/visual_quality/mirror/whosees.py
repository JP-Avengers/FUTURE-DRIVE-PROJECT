import sys; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import numpy as np, vtc
job, out = sys.argv[1:3]; cam = vtc.cameras(job); c4 = np.load(out + "/sheet_000.npz")["v"]; n = np.cross(c4[1] - c4[0], c4[3] - c4[0]); n /= np.linalg.norm(n); w, h, fx, fy, cx, cy = cam["K"]; ctr = c4.mean(0); L = []
for k in range(len(cam["ids"])):
    T = cam["T"][k]; X = (c4 - T[:3, 3]) @ T[:3, :3]
    if (X[:, 2] < 0.2).any(): continue
    u, v = X[:, 0] / X[:, 2] * fx + cx, X[:, 1] / X[:, 2] * fy + cy
    if (u < 4).any() or (u > w - 5).any() or (v < 4).any() or (v > h - 5).any(): continue
    dvec = T[:3, 3] - ctr; dist = np.linalg.norm(dvec); L.append((k, round(float(abs(dvec @ n) / dist), 2), round(float(dist), 2), round(float(np.ptp(u)), 0)))
print(len(L)); print(L)
