import sys, json, time, os
import numpy as np
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
R = r"<SCRATCH>/vt2/pose_features"
which = sys.argv[1]
job = s2c.LAB if which == "lab" else s2c.CORRIDOR
d = s2c.load(job); t = d["t"]; N = len(t)
sets = {"P_fix": d["P_fix"], "P_new": np.load(os.path.join(R, "out_lab" if which == "lab" else "out_corridor", "poses.npy"))}
if which == "lab":
    sets["dense_only"] = np.load(os.path.join(R, "abl_dense_only", "poses.npy")); sets["feat_only"] = np.load(os.path.join(R, "abl_features_only", "poses.npy"))
out = {}
def sanity(P, ref):
    Rm = P[:, :3, :3]; orth = np.abs(Rm @ np.swapaxes(Rm, 1, 2) - np.eye(3)).max(); det = np.linalg.det(Rm)
    last = np.abs(P[:, 3] - np.array([0, 0, 0, 1])).max()
    step = np.linalg.norm(np.diff(P[:, :3, 3], axis=0), axis=1); step0 = np.linalg.norm(np.diff(ref[:, :3, 3], axis=0), axis=1)
    rel = np.swapaxes(Rm[:-1], 1, 2) @ Rm[1:]; ang = np.degrees(np.arccos(np.clip((np.trace(rel, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    Rr = ref[:, :3, :3]; relr = np.swapaxes(Rr[:-1], 1, 2) @ Rr[1:]; angr = np.degrees(np.arccos(np.clip((np.trace(relr, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    # relative-motion difference between consecutive frames vs the reference (ARKit raw)
    Zp = np.linalg.inv(P[:-1]) @ P[1:]; Zr = np.linalg.inv(ref[:-1]) @ ref[1:]; dz = np.linalg.norm(Zp[:, :3, 3] - Zr[:, :3, 3], axis=1)
    dt = np.diff(t); speed = step / np.maximum(dt, 1e-3)
    z = P[:, 2, 3]; ext = P[:, :3, 3].max(0) - P[:, :3, 3].min(0)
    return dict(finite=bool(np.isfinite(P).all()), orth_err=float(orth), det_min=float(det.min()), det_max=float(det.max()), last_row_err=float(last),
                height_min=float(z.min()), height_med=float(np.median(z)), height_max=float(z.max()), extent=[float(x) for x in ext],
                step_cm_med=float(100 * np.median(step)), step_cm_p99=float(100 * np.percentile(step, 99)), step_cm_max=float(100 * step.max()), argmax_step=int(step.argmax()),
                speed_max_mps=float(speed.max()), rotstep_deg_max=float(ang.max()),
                relmotion_vs_arkit_cm_med=float(100 * np.median(dz)), relmotion_vs_arkit_cm_p99=float(100 * np.percentile(dz, 99)), relmotion_vs_arkit_cm_max=float(100 * dz.max()),
                relmotion_big=[(int(k), round(100 * float(dz[k]), 2)) for k in np.argsort(-dz)[:8]])
for nm, P in sets.items():
    assert P.shape == (N, 4, 4), P.shape
    s = sanity(P, d["P_raw"]); mv = np.linalg.norm(P[:, :3, 3] - d["P_fix"][:, :3, 3], axis=1)
    s["moved_vs_fix_cm"] = [round(100 * float(x), 1) for x in (np.median(mv), np.percentile(mv, 90), mv.max())]
    out[nm] = dict(sanity=s); print(nm, json.dumps(s), flush=True)
for nm, P in sets.items():
    for tag, kw in (("default", {}), ("seed1_step5", dict(seed=1, step=5))):
        if nm == "feat_only" and tag != "default": continue
        t0 = time.time(); c = s2c.driftcurve(d, P, **kw); sc = s2c.drift_score(c)
        out[nm][tag] = dict(score=sc, curve=c)
        print(nm, tag, sc, [(x["gap_s"], x["pairs"], x["med_cm"], x["p90_cm"]) for x in c], f"{time.time()-t0:.0f}s", flush=True)
json.dump(out, open(f"v1_drift_{which}.json", "w"), indent=1)
