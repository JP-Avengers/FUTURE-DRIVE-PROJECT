import sys, time, numpy as np, cv2, os, pickle, json
import pfeat as pf, s2c
name = sys.argv[1]; job = s2c.LAB if name=="lab" else s2c.CORRIDOR; env = os.environ.get
d = s2c.load(job); E = pickle.load(open(f"cache/edges_{name}.pkl","rb")); edges = E["edges"] if env("FEAT","1")=="1" else []; A = E["A"]; t = d["t"]
def show(nm, PP):
    c = s2c.driftcurve(d, PP); print(nm, s2c.drift_score(c), [(x["gap_s"], x["med_cm"]) for x in c]); c7 = s2c.driftcurve(d, PP, step=7, seed=3); print("     alt-sample", s2c.drift_score(c7), [(x["gap_s"], x["med_cm"]) for x in c7], flush=True)
if env("BASE"): show("P_fix", d["P_fix"])
t0 = time.time(); dn = pf.Dense(d, A); jumps = pf.jump_edges(d)
odo = pf.make_odo(d[env("SRC","P_raw")], t, jumps, sig_t=float(env("ST","0.002")), sig_t_rel=float(env("STR","0.01")), sig_r_deg=float(env("SR","0.03")))
loops = pf.make_loops(edges, info_scale=float(env("IS","0.1"))); pri = dict(tilt_ref=d["P_raw"], pos_ref=d["P_fix"], sig_anchor_t=float(env("SA","0.1")), sig_tilt_deg=float(env("TILT","0.3")))
P, info = pf.optimise(d["P_fix"], odo, loops, **pri); print("stage A: pruned", info["pruned"], "of", len(edges), "%.1fs"%(time.time()-t0)); show("A", P)
loops["w"] = np.where(info["keep"], info["weights"], 0.0) if len(edges) else None
pairs, ov = pf.dense_pairs(d, A, P, dn, min_gap=float(env("DGAP","3")), per_anchor=int(env("PER","12")), min_overlap=float(env("DOV","0.2"))); print("dense pairs", len(pairs), "%.1fs"%(time.time()-t0))
for outer in range(int(env("OUTER","3"))):
    tau = (0.08, 0.06, 0.05, 0.05, 0.05)[outer]
    de, st = pf.dense_edges(dn, A, pairs, P, tau=tau, scale=float(env("DS","0.1")))
    print(f"outer {outer}: tau {tau} dense edges {len(st)} med |r| {np.median([s['med_r_cm'] for s in st]):.2f} cm, agree_frac med {np.median([s['agree_frac'] for s in st]):.3f} %.1fs"%(time.time()-t0))
    P = pf.gn(P, [odo, loops, de], **pri); show(f"B{outer}", P)
mv = np.linalg.norm(P[:,:3,3]-d["P_fix"][:,:3,3],axis=1); print("moved vs P_fix: med %.1f cm p90 %.1f max %.1f"%(100*np.median(mv),100*np.percentile(mv,90),100*mv.max()), "total %.1fs"%(time.time()-t0))
np.save(f"cache/P_{name}_{env('TAG','dense')}.npy", P)
