import sys, json, os
import numpy as np
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
R = r"<SCRATCH>/vt2/pose_features"
d = s2c.load(s2c.LAB); P0 = d["P_fix"]; Pr = d["P_raw"]; P1 = np.load(os.path.join(R, "out_lab", "poses.npy")); t = d["t"]
np.set_printoptions(precision=1, suppress=True, linewidth=250)
# engine correction = P_fix * inv(P_raw): piecewise? show translation of the correction applied to camera positions
corr = np.linalg.norm(P0[:, :3, 3] - Pr[:, :3, 3], axis=1) * 100
mv = np.linalg.norm(P1[:, :3, 3] - P0[:, :3, 3], axis=1) * 100; mvr = np.linalg.norm(P1[:, :3, 3] - Pr[:, :3, 3], axis=1) * 100
for a, b in ((498, 514), (642, 652), (752, 770), (903, 916), (1522, 1536)):
    print(f"kf {a}..{b}")
    print(" dt        ", np.diff(t[a:b + 1]))
    print(" step raw  ", 100 * np.linalg.norm(np.diff(Pr[a:b + 1, :3, 3], axis=0), axis=1))
    print(" step fix  ", 100 * np.linalg.norm(np.diff(P0[a:b + 1, :3, 3], axis=0), axis=1))
    print(" step new  ", 100 * np.linalg.norm(np.diff(P1[a:b + 1, :3, 3], axis=0), axis=1))
    print(" |fix-raw| ", corr[a:b + 1]); print(" |new-fix| ", mv[a:b + 1]); print(" |new-raw| ", mvr[a:b + 1])
# how many keyframes have an engine correction that differs from the neighbours' by > 10 cm (engine "repaired" keyframes)
c = P0[:, :3, 3] - Pr[:, :3, 3]; from scipy.ndimage import median_filter
cm = np.stack([median_filter(c[:, i], 41, mode="nearest") for i in range(3)], 1); loc = np.linalg.norm(c - cm, axis=1) * 100
rep = np.nonzero(loc > 8)[0]; print("keyframes whose engine correction departs > 8 cm from the local median correction:", len(rep), rep.tolist())
print("for those: |new-fix| median %.1f cm; all others median %.1f cm" % (np.median(mv[rep]), np.median(np.delete(mv, rep))))
