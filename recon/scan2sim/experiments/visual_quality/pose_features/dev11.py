import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr, pf_eval as pe
d = s2c.load(s2c.LAB); t = d["t"]; EF = pickle.load(open("EF.pkl", "rb"))
def run(name, base="P_fix", q_t=0.01, q_r=0.3, phi=9.0, ft=0.005, frr=0.2, sg=1.0, E=EF):
    odo = pr.odometry(d[base], t, q_t, np.radians(q_r)); t0 = time.time(); Pn, info = pr.solve(d, d["P_fix"], odo, E, phi=phi, ft=ft, frr=np.radians(frr), sg=np.radians(sg))
    mv = np.linalg.norm(Pn[:, :3, 3] - d["P_fix"][:, :3, 3], axis=1) * 100; c = info["chi2_loop"]
    print(f"{name}: {time.time() - t0:.1f}s it {info['iters']} w<0.5 {(info['w_loop'] < 0.5).sum()}/{len(E)} chi2 loop p50 {np.median(c):.1f} p90 {np.percentile(c, 90):.0f} odo chi2 p50 {np.median(info['chi2_odo']):.2f} p99 {np.percentile(info['chi2_odo'], 99):.1f} moved p50 {np.median(mv):.1f} max {mv.max():.1f}")
    a = pe.show(name + " official", s2c.driftcurve(d, Pn)); b = pe.show(name + " alt", pe.alt_curve(d, Pn)); return Pn, info
run("fix q.01"); run("raw q.01", base="P_raw")
run("fix q.02", q_t=0.02, q_r=0.5); run("fix q.005", q_t=0.005, q_r=0.15)
run("fix q.01 floor 1cm/.4deg", ft=0.01, frr=0.4); run("fix q.01 floor 2cm/.8deg", ft=0.02, frr=0.8)
run("fix q.01 phi 25", phi=25.0); run("fix q.01 phi 3", phi=3.0)
