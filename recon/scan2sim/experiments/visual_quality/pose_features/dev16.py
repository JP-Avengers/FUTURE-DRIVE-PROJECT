import sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, glob, os
d = s2c.load(sys.argv[1]); t = d["t"]; N = len(t); P = d["P_raw"]; a, b = int(sys.argv[2]), int(sys.argv[3]); deltas = list(range(-3, 4))
# raw depth (not the engine-filtered keyframe depth): depth/<frame>.png
dfiles = sorted(glob.glob(os.path.join(d["src"], "depth", "*"))); print("raw depth files", len(dfiles), os.path.basename(dfiles[0]), os.path.basename(dfiles[-1]))
ks = list(range(a, b, 2)); rows = sorted(set(int(d["row"][k]) + dl for k in ks for dl in deltas)); fr = s2c.read_frames(d["video"], rows)
score = {dl: [] for dl in deltas}; jpg = {dl: [] for dl in deltas}
for k in ks:
    D = s2c.depth(d, k); val = (D > 0.2).astype(np.uint8); Df = cv2.GaussianBlur(D, (0, 0), 0.7)
    gd = np.hypot(cv2.Sobel(Df, cv2.CV_32F, 1, 0), cv2.Sobel(Df, cv2.CV_32F, 0, 1)); ok = cv2.erode(val, np.ones((5, 5), np.uint8)) > 0; gd = np.where(ok, np.minimum(gd, 0.5), 0)
    if (gd > 0.1).sum() < 200: continue
    small = cv2.imread(d["fr"]["color"][k], cv2.IMREAD_GRAYSCALE).astype(np.float32)
    for dl in deltas:
        g = cv2.cvtColor(cv2.resize(fr[int(d["row"][k]) + dl], (256, 192), interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2GRAY).astype(np.float32)
        gg = np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)); m = ok
        score[dl].append(float(np.corrcoef(gd[m], gg[m])[0, 1])); jpg[dl].append(float(np.abs(g - small).mean()))
for dl in deltas: print(f"offset {dl:+d}: depth-edge / image-edge correlation {np.mean(score[dl]):.4f}   | mean abs diff to engine keyframe jpg {np.mean(jpg[dl]):.2f}   (n {len(score[dl])})")
best = np.array([[score[dl][n] for dl in deltas] for n in range(len(score[0]))]).argmax(1); print("per-frame best offset histogram", dict(zip(deltas, np.bincount(best, minlength=len(deltas)).tolist())))
