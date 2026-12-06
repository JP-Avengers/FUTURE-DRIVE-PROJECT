import os
"""figure 1: drift curve (reads m1_lab.json, written by m1_drift.py -> s2c.driftcurve(d, P_fix)); figure 2: 12 min vs 3 min comparison at viewpoints 79 and 40"""
import sys, json, cv2, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
c = json.load(open("m1_lab.json"))["lab_curve"]; W, H = 1100, 640; L, R, T, B = 90, 30, 70, 110
im = np.full((H, W, 3), 255, np.uint8); F = cv2.FONT_HERSHEY_SIMPLEX; ymax = 25.0
Y = lambda v: int(H - B - (H - B - T) * v / ymax); n = len(c); bw = (W - L - R) / n
cv2.putText(im, "LAB capture (12 min): depth disagreement vs time gap between two views of the same surface", (L, 30), F, .6, (0, 0, 0), 1, cv2.LINE_AA)
cv2.putText(im, "bar = median, whisker top = 90th percentile.  fixed poses of the current engine (P_fix)", (L, 55), F, .5, (80, 80, 80), 1, cv2.LINE_AA)
for g in range(0, 26, 5):
    cv2.line(im, (L, Y(g)), (W - R, Y(g)), (225, 225, 225), 1); cv2.putText(im, str(g), (L - 35, Y(g) + 5), F, .5, (0, 0, 0), 1, cv2.LINE_AA)
cv2.putText(im, "cm", (20, Y(12)), F, .5, (0, 0, 0), 1, cv2.LINE_AA)
for i, x in enumerate(c):
    x0, x1 = int(L + i * bw + 12), int(L + (i + 1) * bw - 12); gap = int(x["gap_s"].split("-")[0]); col = (90, 160, 60) if gap < 60 else ((60, 140, 230) if gap < 120 else (50, 50, 200))
    cv2.rectangle(im, (x0, Y(x["med_cm"])), (x1, Y(0)), col, -1); xm = (x0 + x1) // 2
    cv2.line(im, (xm, Y(x["med_cm"])), (xm, Y(x["p90_cm"])), (0, 0, 0), 2); cv2.line(im, (xm - 8, Y(x["p90_cm"])), (xm + 8, Y(x["p90_cm"])), (0, 0, 0), 2)
    cv2.putText(im, f'{x["med_cm"]:.2f}', (x0 + 6, Y(x["med_cm"]) - 8), F, .55, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(im, x["gap_s"] + " s", (x0 + 2, H - B + 25), F, .55, (0, 0, 0), 1, cv2.LINE_AA); cv2.putText(im, f'n={x["pairs"]}', (x0 + 6, H - B + 48), F, .45, (100, 100, 100), 1, cv2.LINE_AA)
for v in (0.88, 2.0): cv2.line(im, (L, Y(v)), (W - R, Y(v)), (200, 80, 0), 1, cv2.LINE_AA)
cv2.putText(im, "thin blue lines: 0.88 cm = depth noise (views < 3 s apart)", (L + 8, Y(9.5)), F, .5, (200, 80, 0), 1, cv2.LINE_AA)
cv2.putText(im, "and 2 cm = one voxel of the mesh", (L + 8, Y(8.3)), F, .5, (200, 80, 0), 1, cv2.LINE_AA)
cv2.putText(im, "time gap between the two keyframes", (L + 330, H - 20), F, .55, (0, 0, 0), 1, cv2.LINE_AA)
cv2.rectangle(im, (L + 160, T + 5), (L + 175, T + 20), (90, 160, 60), -1); cv2.putText(im, "gap < 60 s: within 1 voxel", (L + 185, T + 18), F, .5, (0, 0, 0), 1, cv2.LINE_AA)
cv2.rectangle(im, (L + 160, T + 28), (L + 175, T + 43), (60, 140, 230), -1); cv2.putText(im, "60-120 s: 1.5 voxel", (L + 185, T + 41), F, .5, (0, 0, 0), 1, cv2.LINE_AA)
cv2.rectangle(im, (L + 160, T + 51), (L + 175, T + 66), (50, 50, 200), -1); cv2.putText(im, "120 s or more: 3+ voxels", (L + 185, T + 64), F, .5, (0, 0, 0), 1, cv2.LINE_AA)
cv2.imwrite("fig_drift_curve.png", im)
d = s2c.load(s2c.LAB); F3 = "<SCRATCH>/vt/one_first3/build/mesh_raw.ply"
s2c.compare(d, [("whole 12 min", d["mesh"], d["P_fix"]), ("first 3 min only", F3, d["P_fix"])], [79, 40], "fig_compare_12min_vs_3min.png", size=(640, 480))
