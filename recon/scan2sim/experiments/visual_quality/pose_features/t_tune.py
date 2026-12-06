import sys, time, numpy as np, cv2, os, pickle, json
import pfeat as pf, s2c
name = sys.argv[1]; job = s2c.LAB if name=="lab" else s2c.CORRIDOR
d = s2c.load(job); E = pickle.load(open(f"cache/edges_{name}.pkl","rb")); A = E["A"]; t = d["t"]; dn = pf.Dense(d, A); jumps = pf.jump_edges(d)
def show(nm, PP):
    c = s2c.driftcurve(d, PP); c2 = s2c.driftcurve(d, PP, step=5, max_pairs=1200, seed=11)
    print(f"{nm:34s} official {s2c.drift_score(c)['short_cm']:.2f}/{s2c.drift_score(c)['long_cm']} | big-sample {s2c.drift_score(c2)['short_cm']:.2f}/{s2c.drift_score(c2)['long_cm']}  " + " ".join(f"{x['med_cm']}" for x in c2) + "  n=" + ",".join(str(x['pairs']) for x in c2), flush=True)
show("P_fix", d["P_fix"])
ovc = {}
def run(tag, FEAT=1, ST=0.004, STR=0.01, SR=0.06, IS=0.1, SA=0.1, TILT=0.3, DGAP=3.0, PER=20, DOV=0.1, DS=0.1, OUTER=3, SRC="P_raw"):
    edges = E["edges"] if FEAT else []
    odo = pf.make_odo(d[SRC], t, jumps, sig_t=ST, sig_t_rel=STR, sig_r_deg=SR); loops = pf.make_loops(edges, info_scale=IS); pri = dict(tilt_ref=d["P_raw"], pos_ref=d["P_fix"], sig_anchor_t=SA, sig_tilt_deg=TILT)
    P, info = pf.optimise(d["P_fix"], odo, loops, **pri); loops["w"] = np.where(info["keep"], info["weights"], 0.0) if len(edges) else None
    key = (FEAT, ST, SR, IS, SA); 
    if "ov" not in ovc: ovc["ov"] = pf.overlap_matrix(d, A, P, dn)          # overlap from the stage-A poses of the first config (poses differ by cm only)
    pairs, _ = pf.dense_pairs(d, A, P, dn, min_gap=DGAP, per_anchor=PER, min_overlap=DOV, ov=ovc["ov"])
    for outer in range(OUTER):
        de, st = pf.dense_edges(dn, A, pairs, P, tau=(0.08, 0.06, 0.05, 0.05, 0.05, 0.05)[outer], scale=DS); P = pf.gn(P, [odo, loops, de], **pri)
    show(f"{tag} [{len(pairs)}p/{len(st)}e]", P); np.save(f"cache/P_{name}_{tag}.npy", P)
cfgs = dict(base={}, st8=dict(ST=0.008, SR=0.12), per40=dict(PER=40), dgap1=dict(DGAP=1.0), ds03=dict(DS=0.3), outer5=dict(OUTER=5), dov05_per40=dict(DOV=0.05, PER=40), tilt1=dict(TILT=1.0), nofeat=dict(FEAT=0), sa03=dict(SA=0.3))
for k in (sys.argv[2].split(",") if len(sys.argv) > 2 else cfgs): run(k, **cfgs[k])
