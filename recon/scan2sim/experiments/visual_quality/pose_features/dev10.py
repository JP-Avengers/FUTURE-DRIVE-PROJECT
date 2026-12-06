import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr, pf_eval as pe
d = s2c.load(s2c.LAB); t = d["t"]; tt = t - t[0]; R = pickle.load(open("pairs_lab_v2.pkl", "rb")); F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); Dall = pr.load_depths(d)
for r in R:
    if "Xi" in r: r["rel_spread"] = r["spread"] / max(float(np.median(r["Xi"][:, 2])), 0.1)
np.set_printoptions(linewidth=250); B = 60; nb = 12
def blocks(E):
    G = np.zeros((nb, nb), int)
    for r in E: G[int(tt[r["i"]] // B), int(tt[r["j"]] // B)] += 1
    return G
def report(name, Pn, info, E, t0):
    mv = np.linalg.norm(Pn[:, :3, 3] - d["P_fix"][:, :3, 3], axis=1) * 100
    print(f"{name}: {time.time() - t0:.1f}s iters {info['iters']} loops w<0.5 {(info['w_loop'] < 0.5).sum()}/{len(E)} moved cm p50 {np.median(mv):.1f} p95 {np.percentile(mv, 95):.1f} max {mv.max():.1f}", flush=True)
    pe.show(name + " official", s2c.driftcurve(d, Pn)); pe.show(name + " alt", pe.alt_curve(d, Pn))
acc = [r for r in R if pr.accept(r, pr.CRIT)]; print("accepted feature pairs", len(acc)); print(blocks(acc))
t0 = time.time(); EF = [e for e in pr.refine_pairs(d, F, acc, Dall) if e is not None]; EF = [e for e in EF if e["agree"] >= 0.55 and e["med"] <= 0.03]; print("refined feature edges", len(EF), f"{time.time() - t0:.0f}s", flush=True)
base = sys.argv[1] if len(sys.argv) > 1 else "P_raw"; odo = pr.odometry(d[base], t, 0.01, np.radians(0.3))
t0 = time.time(); PA, info = pr.solve(d, d["P_fix"], odo, EF); report("A feat", PA, info, EF, t0); np.save("PA.npy", PA); pickle.dump(EF, open("EF.pkl", "wb"))
Pc = PA; ED = []
for rnd in range(2):
    t0 = time.time(); C = pp.candidates2(F, Pc, t, look_tol=1.0, per_bucket=2, max_per_frame=20); ED = pr.dense_pairs(d, Pc, C, Dall, near0=0.15)
    print(f"round {rnd}: dense candidates {len(C)} accepted {len(ED)} {time.time() - t0:.0f}s"); print(blocks(ED), flush=True)
    t0 = time.time(); Pc, info = pr.solve(d, Pc, odo, EF + ED); report(f"B{rnd} feat+dense", Pc, info, EF + ED, t0); np.save(f"PB{rnd}.npy", Pc); pickle.dump(ED, open(f"ED{rnd}.pkl", "wb"))
