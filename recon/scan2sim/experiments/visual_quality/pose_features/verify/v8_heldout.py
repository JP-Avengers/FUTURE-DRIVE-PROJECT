"""held-out check: SIFT matches between passes (pose-independent matching: no pose gate; 3D-3D RANSAC only picks inliers).
For each pose set: 2D reprojection error (px at 960x720) of keypoint a's 3D point moved into frame b vs the matched keypoint in b, and the 3D gap (cm).
The dense-only poses never used features, so for them this is a genuinely independent measurement."""
import sys, json, os
import numpy as np
sys.dont_write_bytecode = True
R = r"<SCRATCH>/vt2/pose_features"
sys.path.insert(0, R); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c, pfeat as pf
d = s2c.load(s2c.LAB); t = d["t"]; P0 = d["P_fix"]
sets = {"P_fix": P0, "P_new": np.load(os.path.join(R, "out_lab", "poses.npy")), "dense_only": np.load(os.path.join(R, "abl_dense_only", "poses.npy")), "feat_only": np.load(os.path.join(R, "abl_features_only", "poses.npy"))}
A, F = pf.load_feats(os.path.join(R, "out_lab", "features.npz")); dn = pf.Dense(d, A)
pairs, _ = pf.candidates(d, A, P0, dn, min_gap=20.0, min_overlap=0.15, max_angle=60.0, per_cluster=None, sep=0.0, log=lambda s: None)
rng = np.random.default_rng(7); pairs = pairs[rng.permutation(len(pairs))[:2500]]
w, h, fx, fy, cx, cy = d["K"]; s = pf.IMG_W / w
rec = []
for n, (a, b) in enumerate(pairs):
    m = pf.match_desc(F[a]["desc"], F[b]["desc"], ratio=0.75)            # no pose gate
    if len(m) < 15: continue
    Xa, Xb = F[a]["X"][m[:, 0]].astype(np.float64), F[b]["X"][m[:, 1]].astype(np.float64)
    r = pf.ransac_rigid(Xa, Xb, np.random.default_rng(n), min_inl=15)
    if r is None: continue
    T, inl = r
    ok, s2, area = pf.spread_ok(Xa[inl], F[a]["xy"][m[inl, 0]])
    if not ok: continue
    xa, xb = Xa[inl], Xb[inl]; ub = F[b]["xy"][m[inl, 1]].astype(np.float64); row = [t[A[b]] - t[A[a]], int(A[a]), int(A[b]), int(inl.sum())]
    for nm, P in sets.items():
        Tab = np.linalg.inv(P[A[b]]) @ P[A[a]]; q = xa @ Tab[:3, :3].T + Tab[:3, 3]; g3 = np.linalg.norm(q - xb, axis=1)
        u = ((q[:, 0] / np.maximum(q[:, 2], 1e-3) * fx + cx) + 0.5) * s - 0.5; v = ((q[:, 1] / np.maximum(q[:, 2], 1e-3) * fy + cy) + 0.5) * s - 0.5
        px = np.hypot(u - ub[:, 0], v - ub[:, 1]); row += [float(np.median(px)), float(100 * np.median(g3))]
    rec.append(row)
rec = np.array(rec); names = list(sets); out = dict(pairs_tried=int(len(pairs)), pairs_verified=int(len(rec)), bins=[])
print("pairs tried", len(pairs), "verified by RANSAC (>=15 inliers, spread ok)", len(rec))
for lo, hi in ((20, 60), (60, 120), (120, 240), (240, 480), (480, 900), (20, 900)):
    mk = (rec[:, 0] > lo) & (rec[:, 0] <= hi)
    if mk.sum() < 5: continue
    o = dict(gap=f"{lo}-{hi}", pairs=int(mk.sum()))
    for i, nm in enumerate(names): o[nm] = dict(reproj_px_med=round(float(np.median(rec[mk, 4 + 2 * i])), 2), reproj_px_p90=round(float(np.percentile(rec[mk, 4 + 2 * i], 90)), 2), gap3d_cm_med=round(float(np.median(rec[mk, 5 + 2 * i])), 2), gap3d_cm_p90=round(float(np.percentile(rec[mk, 5 + 2 * i], 90)), 2))
    out["bins"].append(o); print(o, flush=True)
i0, i1, i2 = 5, 7, 9
out["paired_all"] = dict(new_better_than_fix_pct=round(100 * float((rec[:, i1] < rec[:, i0] - 0.3).mean()), 1), new_worse_than_fix_pct=round(100 * float((rec[:, i1] > rec[:, i0] + 0.3).mean()), 1),
                         dense_only_better_pct=round(100 * float((rec[:, i2] < rec[:, i0] - 0.3).mean()), 1), dense_only_worse_pct=round(100 * float((rec[:, i2] > rec[:, i0] + 0.3).mean()), 1))
print(out["paired_all"]); json.dump(out, open("v8_heldout.json", "w"), indent=1)
