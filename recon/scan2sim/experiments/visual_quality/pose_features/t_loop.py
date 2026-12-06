import sys, time, numpy as np, cv2, os, pickle
import pfeat as pf, s2c
name = sys.argv[1]; job = s2c.LAB if name=="lab" else s2c.CORRIDOR
d = s2c.load(job); A, F = pf.load_feats(f"cache/feat_{name}.npz"); P = d["P_fix"]
t0=time.time(); dn = pf.Dense(d, A); print("dense", round(time.time()-t0,1), dn.X.nbytes/1e6, "MB")
t0=time.time(); pairs, ov = pf.candidates(d, A, P, dn, per_cluster=int(sys.argv[2]) if len(sys.argv)>2 else 2, min_overlap=float(os.environ.get("OV","0.25")), max_angle=float(os.environ.get("ANG","50")), sep=float(os.environ.get("SEP","1.5"))); print("cand", round(time.time()-t0,1))
if len(sys.argv) > 3: pairs = pairs[::int(sys.argv[3])]
edges, why = pf.loop_edges(d, A, F, dn, pairs, P)
pickle.dump(dict(A=A, pairs=pairs, edges=edges, why=why), open(f"cache/edges_{name}.pkl","wb"))
if edges:
    for key in ("matches","inliers","n_agree","agree_frac","med_dz_cm","feat_rms_cm","prior_dpos_cm","prior_ddeg","refine_shift_cm","area","sigma2"):
        v = np.array([e["st"][key] for e in edges]); print(key, np.percentile(v,[0,10,50,90,100]).round(2))
    gap = d["t"][[e["j"] for e in edges]] - d["t"][[e["i"] for e in edges]]; print("gap s", np.percentile(gap,[0,10,50,90,100]).round(0))
    cover = np.zeros(len(A), int)
    for e in edges: cover[e["a"]] += 1; cover[e["b"]] += 1
    print("anchors with >=1 edge: %d / %d ; median edges per anchor %d"%((cover>0).sum(), len(A), np.median(cover)))
