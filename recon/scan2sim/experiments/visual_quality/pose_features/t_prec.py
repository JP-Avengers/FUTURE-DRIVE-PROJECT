import sys, numpy as np, cv2, pickle
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); E = pickle.load(open("cache/edges_lab.pkl","rb")); A, F = pf.load_feats("cache/feat_lab.npz"); edges = E["edges"]
rng = np.random.default_rng(5); sel = rng.permutation(len(edges))[:12]; rows = []; s = 640/960
for n, i in enumerate(sel):
    e = edges[i]; a, b = e["a"], e["b"]; ia = cv2.resize(s2c.color_small(d, e["i"])[:, :, ::-1], (640, 480)); ib = cv2.resize(s2c.color_small(d, e["j"])[:, :, ::-1], (640, 480)); im = np.hstack([ia, ib])
    for ka, kb in e["m"]:
        pa = F[a]["xy"][ka] * s; pb = F[b]["xy"][kb] * s; col = tuple(int(c) for c in rng.integers(60, 255, 3)); cv2.line(im, (int(pa[0]), int(pa[1])), (int(pb[0]) + 640, int(pb[1])), col, 1, cv2.LINE_AA)
    st = e["st"]; cv2.putText(im, f"#{n} kf {e['i']}-{e['j']} gap {d['t'][e['j']]-d['t'][e['i']]:.0f}s inl {st['inliers']} agree {st['n_agree']} ({st['agree_frac']:.2f}) prior d {st['prior_dpos_cm']}cm {st['prior_ddeg']}deg", (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA); rows.append(im)
cv2.imwrite("loop_pairs_1.jpg", np.vstack([np.hstack(rows[i:i+2]) for i in range(0, 6, 2)])); cv2.imwrite("loop_pairs_2.jpg", np.vstack([np.hstack(rows[i:i+2]) for i in range(6, 12, 2)]))
