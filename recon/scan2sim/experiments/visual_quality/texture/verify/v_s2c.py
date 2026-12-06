import os
"""verifier: shared metrics for P_fix and the C poses; pose sanity"""
import sys, json, time, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
T = "<SCRATCH>/vt2/texture"
d = s2c.load(s2c.LAB); P0 = d["P_fix"]; P1 = np.load(T + "/C_lab_rigid/poses.npy"); ks = json.load(open(T + "/C_lab_rigid/frames.json")); out = {}
def sane(P, name):
    R = P[:, :3, :3]; ortho = float(np.abs(R @ R.transpose(0, 2, 1) - np.eye(3)).max()); det = np.linalg.det(R); last = float(np.abs(P[:, 3] - [0, 0, 0, 1]).max())
    c = P[:, :3, 3]; step = np.linalg.norm(np.diff(c, axis=0), axis=1); dt = np.diff(d["t"]); sp = step / np.maximum(dt, 1e-3)
    Rr = R[:-1].transpose(0, 2, 1) @ R[1:]; ang = np.degrees(np.arccos(np.clip((np.trace(Rr, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    return dict(name=name, ortho_err=ortho, det_min=float(det.min()), det_max=float(det.max()), last_row_err=last, finite=bool(np.isfinite(P).all()),
                z_min=float(c[:, 2].min()), z_med=float(np.median(c[:, 2])), z_max=float(c[:, 2].max()), xy_extent=[float(np.ptp(c[:, 0])), float(np.ptp(c[:, 1]))],
                step_cm_med=float(100 * np.median(step)), step_cm_p99=float(100 * np.percentile(step, 99)), step_cm_max=float(100 * step.max()), speed_max_mps=float(sp.max()),
                turn_deg_med=float(np.median(ang)), turn_deg_p99=float(np.percentile(ang, 99)), turn_deg_max=float(ang.max()), dt_max=float(dt.max()))
out["sane_fix"] = sane(P0, "P_fix"); out["sane_C"] = sane(P1, "C"); print(json.dumps(out["sane_fix"])); print(json.dumps(out["sane_C"]), flush=True)
ch = np.nonzero(np.abs(P1 - P0).reshape(len(P0), -1).max(1) > 1e-9)[0]; out["changed"] = int(len(ch)); out["changed_subset_of_sel"] = bool(set(ch.tolist()) <= set(ks))
dtm = np.linalg.norm(P1[ch, :3, 3] - P0[ch, :3, 3], axis=1) * 1000; Rr = P1[ch, :3, :3].transpose(0, 2, 1) @ P0[ch, :3, :3]; da = np.degrees(np.arccos(np.clip((np.trace(Rr, axis1=1, axis2=2) - 1) / 2, -1, 1)))
out["C_move"] = dict(mm_med=float(np.median(dtm)), mm_p90=float(np.percentile(dtm, 90)), mm_max=float(dtm.max()), deg_med=float(np.median(da)), deg_p90=float(np.percentile(da, 90)), deg_max=float(da.max())); print(out["changed"], out["C_move"], flush=True)
# smoothness of the C poses relative to their neighbours: jump of a refined frame against its (unrefined) neighbour vs the same in P_fix
for name, P in (("fix", P0), ("C", P1)):
    t0 = time.time(); c = s2c.driftcurve(d, P); out["drift_" + name] = dict(curve=c, score=s2c.drift_score(c)); print(name, "default", out["drift_" + name]["score"], [(x["gap_s"], x["pairs"], x["med_cm"]) for x in c], round(time.time() - t0), flush=True)
    t0 = time.time(); c = s2c.driftcurve(d, P, step=5, seed=1); out["drift_s1_" + name] = dict(curve=c, score=s2c.drift_score(c)); print(name, "seed1 step5", out["drift_s1_" + name]["score"], [(x["gap_s"], x["pairs"], x["med_cm"]) for x in c], round(time.time() - t0), flush=True)
    out["viol_" + name] = s2c.violation_rate(d, d["mesh"], P); print(name, "violation", out["viol_" + name], flush=True)
out["viol_C_selected_only_every1"] = None
out["components_base"] = s2c.components(d["mesh"]); print(out["components_base"], flush=True)
out["components_C_mesh"] = s2c.components(T + "/C_lab_rigid/mesh_c.ply"); out["viol_Cmesh_Cposes"] = s2c.violation_rate(d, T + "/C_lab_rigid/mesh_c.ply", P1); out["viol_Cmesh_fix"] = s2c.violation_rate(d, T + "/C_lab_rigid/mesh_c.ply", P0)
print(out["components_C_mesh"], out["viol_Cmesh_Cposes"], out["viol_Cmesh_fix"])
json.dump(out, open(T + "/verify/v_s2c.json", "w"), indent=1)
