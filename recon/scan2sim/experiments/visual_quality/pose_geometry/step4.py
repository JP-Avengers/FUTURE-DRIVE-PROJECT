import sys, time, numpy as np, pickle, json, itertools
from fraglib import *
import reglib as rl
job, out, tag = sys.argv[1], sys.argv[2], sys.argv[3]
d = s2c.load(job); P = d["P_fix"]; t = d["t"]; E = pickle.load(open(os.path.join(out, f"edges_{tag}.pkl"), "rb")); segs, res = E["segs"], E["res"]; n = len(segs)
base = s2c.driftcurve(d, P); print("base ", [c["med_cm"] for c in base], s2c.drift_score(base))
def graph(unit=0.04, nmin=800, mu=1.0, sig_t=0.01, sig_yaw=0.15, sig_rp=0.05, interp=True, maxshift=0.6, maxang=8.0, verbose=True, use_adj=True):
    odo = [(f, f + 1, rl.odo_info(P[segs[f + 1][0], :3, 3], sig_t, sig_yaw, sig_rp)) for f in range(n - 1)]
    loops = []; rej = 0
    for r in res:
        if not r["ok"]: continue
        if r["j"] == r["i"] + 1 and not use_adj: continue
        s = r["st"]
        if s["n"] < nmin or r["shift_cm"] > 100 * maxshift or r["ang"] > maxang: rej += 1; continue
        loops.append((r["i"], r["j"], rl.log6(r["T"]), r["H"] / unit))
    x, l, chi = rl.solve_graph(n, odo, loops, mu=mu)
    P2 = rl.apply_fragments(P, t, segs, x, interp=interp); c = s2c.driftcurve(d, P2); sc = s2c.drift_score(c)
    mv = np.linalg.norm(P2[:, :3, 3] - P[:, :3, 3], axis=1)
    if verbose: print(f"unit {unit} nmin {nmin} mu {mu} sig_t {sig_t} yaw {sig_yaw} interp {interp} | edges {len(loops)} rejected {rej} pruned {(l < 0.25).sum()} | moved med {100*np.median(mv):.1f} max {100*mv.max():.1f} cm |", [c_["med_cm"] for c_ in c], sc, flush=True)
    return P2, sc, x, l
if __name__ == "__main__":
    for kw in [dict(), dict(mu=4), dict(mu=0.25), dict(unit=0.4), dict(unit=0.004), dict(sig_t=0.003), dict(sig_t=0.03, sig_yaw=0.5), dict(interp=False), dict(nmin=3000), dict(use_adj=False)]:
        graph(**kw)
