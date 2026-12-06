import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr, pf_eval as pe
d = s2c.load(s2c.LAB); t = d["t"]; R = pickle.load(open(sys.argv[1] if len(sys.argv) > 1 else "pairs_lab_v1.pkl", "rb"))
pe.show("P_fix official", s2c.driftcurve(d, d["P_fix"])); pe.show("P_fix alt", pe.alt_curve(d, d["P_fix"]))
acc = [r for r in R if pr.accept(r, pr.CRIT)]
def run(name, base, q_t, q_r, st, sr, phi=9.0, sg=np.radians(1.0), grav=True):
    Pb = d[base]; odo = pr.odometry(Pb, t, q_t, q_r)
    loops = dict(i=np.array([r["i"] for r in acc]), j=np.array([r["j"] for r in acc]), Z=np.array([r["T"] for r in acc]), st=np.full(len(acc), st), sr=np.full(len(acc), sr))
    t0 = time.time(); T, info = pg.optimise(d["P_fix"], odo, loops, grav=dict(sg=sg) if grav else None, phi=phi); Pn = pg.yaw_align(T, d["P_fix"])
    mv = np.linalg.norm(Pn[:, :3, 3] - d["P_fix"][:, :3, 3], axis=1) * 100
    print(f"{name}: {time.time() - t0:.1f}s iters {info['iters']} loops down-weighted(<0.5) {(info['w_loop'] < 0.5).sum()}/{len(acc)} moved cm p50 {np.median(mv):.1f} p95 {np.percentile(mv, 95):.1f} max {mv.max():.1f}")
    pe.show(name + " official", s2c.driftcurve(d, Pn)); pe.show(name + " alt", pe.alt_curve(d, Pn)); return Pn, info
Pn, info = run("raw q.01 st.02", "P_raw", 0.01, np.radians(0.3), 0.02, np.radians(1.0)); np.save("dev3_P.npy", Pn)
run("fix q.01 st.02", "P_fix", 0.01, np.radians(0.3), 0.02, np.radians(1.0))
run("raw q.02 st.02", "P_raw", 0.02, np.radians(0.5), 0.02, np.radians(1.0))
run("raw q.005 st.02", "P_raw", 0.005, np.radians(0.2), 0.02, np.radians(1.0))
run("raw q.01 st.02 nograv", "P_raw", 0.01, np.radians(0.3), 0.02, np.radians(1.0), grav=False)
