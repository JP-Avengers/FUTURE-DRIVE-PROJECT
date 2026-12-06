import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr, pf_eval as pe, pf_refine as rf
d = s2c.load(s2c.LAB); t = d["t"]; R = pickle.load(open("pairs_lab_v1.pkl", "rb")); F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); Dall = pr.load_depths(d)
acc = [r for r in R if pr.accept(r, pr.CRIT)]
for r in acc:      # v1 cache lacks xy: recover inlier matches
    i, j = r["i"], r["j"]; ia, ib = pp.match(F[i], F[j]); e = np.linalg.norm(F[j]["X"][ib] @ r["T"][:3, :3].T + r["T"][:3, 3] - F[i]["X"][ia], axis=1)
    inl = e < 0.015 + 0.015 * np.maximum(F[j]["X"][ib][:, 2], F[i]["X"][ia][:, 2]); r["xyi"] = F[i]["xy"][ia][inl]; r["xyj"] = F[j]["xy"][ib][inl]; r["Xi"] = F[i]["X"][ia][inl]; r["Xj"] = F[j]["X"][ib][inl]
def graph(name, E, base="P_raw", q_t=0.01, q_r=np.radians(0.3), phi=9.0, sg=np.radians(1.0), ft=0.005, frr=np.radians(0.2), quiet=False):
    Pb = d[base]; odo = pr.odometry(Pb, t, q_t, q_r)
    loops = dict(i=np.array([e["i"] for e in E]), j=np.array([e["j"] for e in E]), Z=np.array([e["T"] for e in E]), L=np.array([pg.sqrt_info(e["H"], ft, frr) for e in E]))
    t0 = time.time(); T, info = pg.optimise(d["P_fix"], odo, loops, grav=dict(sg=sg), phi=phi); Pn = pg.yaw_align(T, d["P_fix"])
    mv = np.linalg.norm(Pn[:, :3, 3] - d["P_fix"][:, :3, 3], axis=1) * 100
    print(f"{name}: {time.time() - t0:.1f}s iters {info['iters']} loops w<0.5 {(info['w_loop'] < 0.5).sum()}/{len(E)} moved cm p50 {np.median(mv):.1f} p95 {np.percentile(mv, 95):.1f} max {mv.max():.1f}")
    return Pn, info, pe.show(name + " official", s2c.driftcurve(d, Pn)), pe.show(name + " alt", pe.alt_curve(d, Pn))
if __name__ == "__main__":
    for mode, kw in (("both", {}), ("feat", dict(use_dense=False)), ("dense", dict(use_feat=False))):
        t0 = time.time(); E = [e for e in pr.refine_pairs(d, F, acc, Dall, **kw) if e is not None]; print(mode, "edges", len(E), "of", len(acc), f"{time.time() - t0:.0f}s")
        pickle.dump(E, open(f"edges_v1_{mode}.pkl", "wb"))
        graph(mode + " q.01", E); graph(mode + " q.005", E, q_t=0.005, q_r=np.radians(0.2))
