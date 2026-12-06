import sys, time, numpy as np, cv2, os, pickle, json
import pfeat as pf, s2c
name = sys.argv[1]; job = s2c.LAB if name=="lab" else s2c.CORRIDOR
d = s2c.load(job); E = pickle.load(open(f"cache/edges_{name}.pkl","rb")); edges = E["edges"]; t = d["t"]
src = os.environ.get("SRC", "P_raw"); init = os.environ.get("INIT", "P_fix")
jumps = pf.jump_edges(d); print("jumps", len(jumps), [(k, round(100*a,1)) for k,a in jumps][:20])
odo = pf.make_odo(d[src], t, jumps, sig_t=float(os.environ.get("ST","0.002")), sig_t_rel=float(os.environ.get("STR","0.01")), sig_r_deg=float(os.environ.get("SR","0.03")))
loops = pf.make_loops(edges, info_scale=float(os.environ.get("IS","1.0")))
t0=time.time(); P, info = pf.optimise(d[init], odo, loops, tilt_ref=d["P_raw"], pos_ref=d["P_fix"], sig_anchor_t=float(os.environ.get("SA","1.0")), sig_tilt_deg=float(os.environ.get("TILT","0.3"))); print("optimise %.1fs"%(time.time()-t0), "pruned", info["pruned"], "of", len(edges)); print(info["hist"])
mv = np.linalg.norm(P[:,:3,3]-d["P_fix"][:,:3,3],axis=1); print("moved vs P_fix: med %.1f cm p90 %.1f max %.1f"%(100*np.median(mv),100*np.percentile(mv,90),100*mv.max()))
c2 = info["chi2"]; print("chi2 pct", np.percentile(c2,[10,50,90,99]).round(1) if len(c2) else None)
for nm, PP in (("new", P),):
    c = s2c.driftcurve(d, PP); print(nm, s2c.drift_score(c), [(x["gap_s"], x["pairs"], x["med_cm"], x["p90_cm"]) for x in c])
    c = s2c.driftcurve(d, PP, seed=7); print("   seed7", s2c.drift_score(c), [(x["gap_s"], x["med_cm"]) for x in c])
np.save(f"cache/P_{name}_{os.environ.get('TAG','a')}.npy", P)
