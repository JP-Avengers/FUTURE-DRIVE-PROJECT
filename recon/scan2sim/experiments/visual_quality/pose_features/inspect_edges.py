import os
"""picture of accepted loop pairs with their inlier matches: [frame i | frame j], for judging loop-edge precision by eye.
python inspect_edges.py <job> <pairs.pkl> <out.jpg> [n=12] [seed=0] [sort=random|dt]"""
import sys, pickle, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c, pf_run as pr
d = s2c.load(sys.argv[1]); R = pickle.load(open(sys.argv[2], "rb")); n = int(sys.argv[4]) if len(sys.argv) > 4 else 12; seed = int(sys.argv[5]) if len(sys.argv) > 5 else 0
mode = sys.argv[6] if len(sys.argv) > 6 else "random"
for r in R:
    if "Xi" in r: r["rel_spread"] = r["spread"] / max(float(np.median(r["Xi"][:, 2])), 0.1)
acc = [r for r in R if pr.accept(r, pr.CRIT)]; rng = np.random.default_rng(seed)
sel = [acc[i] for i in rng.permutation(len(acc))[:n]] if mode == "random" else sorted(acc, key=lambda r: -r["dt"])[:n]
fr = s2c.read_frames(d["video"], [d["row"][r["i"]] for r in sel] + [d["row"][r["j"]] for r in sel]); tiles = []; t = d["t"] - d["t"][0]
for r in sel:
    a = cv2.resize(fr[int(d["row"][r["i"]])], (640, 480))[:, :, ::-1]; b = cv2.resize(fr[int(d["row"][r["j"]])], (640, 480))[:, :, ::-1]; im = np.hstack([a, b]).copy(); s = 640 / 960
    for (x1, y1), (x2, y2) in zip(r["xyi"] * s, r["xyj"] * s):
        c = tuple(int(v) for v in np.random.default_rng(int(x1 * 7 + y1)).integers(60, 255, 3)); cv2.line(im, (int(x1), int(y1)), (int(x2) + 640, int(y2)), c, 1, cv2.LINE_AA); cv2.circle(im, (int(x1), int(y1)), 3, c, -1); cv2.circle(im, (int(x2) + 640, int(y2)), 3, c, -1)
    txt = f"#{r['i']} ({t[r['i']]:.0f}s) - #{r['j']} ({t[r['j']]:.0f}s) inl {r['ninl']} dt {r['dt'] * 100:.0f}cm dang {r['dang']:.1f} agree {r['agree']:.2f} med {r['med'] * 100:.1f}cm"
    cv2.rectangle(im, (0, 0), (1280, 22), (0, 0, 0), -1); cv2.putText(im, txt, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA); tiles.append(im)
cols = 2; rows = [np.hstack(tiles[a:a + cols] + [np.zeros_like(tiles[0])] * (cols - len(tiles[a:a + cols]))) for a in range(0, len(tiles), cols)]
cv2.imwrite(sys.argv[3], np.vstack(rows)); print("wrote", sys.argv[3], "accepted", len(acc))
