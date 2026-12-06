"""Corrected keyframe poses from feature loop constraints + a robust pose graph + a joint dense term.

    python run.py <job> <out_dir> [--reuse] [--no-features] [--no-dense] [--eval]

writes  <out_dir>/poses.npy   (N x 4 x 4, camera-optical -> map, same order as s2c.load(job)["t"])
        <out_dir>/result.json (candidate pairs, accepted / pruned edges, how far the poses moved, runtime per stage, [--eval] drift curves)
--reuse      take <out_dir>/features.npz if it exists (skips the video decode + SIFT)
--no-features / --no-dense   ablations
"""
import sys, os, time, json
import numpy as np
import pfeat as pf
import s2c

PARAMS = dict(
    anchor_move=0.20, anchor_turn=12.0, anchor_dt=1.0,            # anchor spacing
    min_gap=20.0, cand_overlap=0.15, cand_angle=60.0,              # feature candidates: different passes, overlapping views
    gate=0.75, min_inl=12,                                         # pose-gated matching (drift bound), RANSAC inliers
    odo_sig_t=0.004, odo_sig_t_rel=0.01, odo_sig_r_deg=0.06,       # ARKit relative motion per keyframe step
    loop_info_scale=0.1, dense_info_scale=0.1,
    sig_anchor_t=0.10, sig_tilt_deg=0.3,                           # robust position prior to the engine's poses, gravity prior to ARKit
    dense_gap=3.0, dense_overlap=0.10, dense_per_anchor=20, dense_outer=3,
)


def run(job, out, reuse=False, use_feat=True, use_dense=True, evaluate=False, log=print, **over):
    p = dict(PARAMS, **over); os.makedirs(out, exist_ok=True); T0 = time.time(); sec = {}
    d = s2c.load(job); t = d["t"]; N = len(t); P_fix, P_raw = d["P_fix"], d["P_raw"]
    A = pf.anchors(d, P_fix, p["anchor_move"], p["anchor_turn"], p["anchor_dt"]); sec["load"] = time.time() - T0
    res = dict(job=job, keyframes=N, anchors=int(len(A)), params=p)

    # 1-2 features
    t1 = time.time(); fp = os.path.join(out, "features.npz"); F = None
    if use_feat:
        if reuse and os.path.exists(fp):
            A2, F = pf.load_feats(fp)
            if len(A2) != len(A) or (A2 != A).any(): F = None
        if F is None:
            F = pf.extract(d, A, log=log); pf.save_feats(fp, A, F)
    sec["features"] = time.time() - t1
    t1 = time.time(); dn = pf.Dense(d, A); sec["dense_maps"] = time.time() - t1

    # 3-5 loop edges
    t1 = time.time(); edges = []; why = {}; n_cand = 0
    if use_feat:
        pairs, _ = pf.candidates(d, A, P_fix, dn, min_gap=p["min_gap"], min_overlap=p["cand_overlap"], max_angle=p["cand_angle"], per_cluster=None, sep=0.0, log=log)
        n_cand = int(len(pairs)); edges, why = pf.loop_edges(d, A, F, dn, pairs, P_fix, min_inl=p["min_inl"], gate=p["gate"], log=log)
    sec["loop_edges"] = time.time() - t1

    # 6 pose graph (stage A)
    t1 = time.time(); jumps = pf.jump_edges(d)
    odo = pf.make_odo(P_raw, t, jumps, sig_t=p["odo_sig_t"], sig_t_rel=p["odo_sig_t_rel"], sig_r_deg=p["odo_sig_r_deg"])
    loops = pf.make_loops(edges, info_scale=p["loop_info_scale"]); pri = dict(tilt_ref=P_raw, pos_ref=P_fix, sig_anchor_t=p["sig_anchor_t"], sig_tilt_deg=p["sig_tilt_deg"])
    P, info = pf.optimise(P_fix, odo, loops, **pri); PA_ = P.copy()
    loops["w"] = np.where(info["keep"], info["weights"], 0.0) if len(edges) else None
    sec["pose_graph"] = time.time() - t1
    res.update(candidate_pairs=n_cand, accepted_edges=len(edges), pruned_edges=int(info["pruned"]), reject_reasons=why,
               arkit_jumps=[dict(keyframe=int(k), step_cm=round(100 * a, 1)) for k, a in jumps])
    if edges:
        gap = t[[e["j"] for e in edges]] - t[[e["i"] for e in edges]]
        res["edge_stats"] = dict(gap_s_pct_10_50_90=[round(float(x), 1) for x in np.percentile(gap, [10, 50, 90])],
                                 inliers_pct_10_50_90=[int(x) for x in np.percentile([e["st"]["inliers"] for e in edges], [10, 50, 90])],
                                 shift_vs_prior_cm_pct_50_90_max=[round(float(x), 1) for x in np.percentile([e["st"]["prior_dpos_cm"] for e in edges], [50, 90, 100])],
                                 rot_vs_prior_deg_pct_50_90_max=[round(float(x), 2) for x in np.percentile([e["st"]["prior_ddeg"] for e in edges], [50, 90, 100])],
                                 dense_agree_frac_median=round(float(np.median([e["st"]["agree_frac"] for e in edges])), 3))
    log(f"pose graph: {len(edges)} loop edges, {info['pruned']} pruned, {len(jumps)} ARKit jump steps weakened")

    # dense term (stage B)
    t1 = time.time(); res["dense"] = []
    if use_dense:
        dp, _ = pf.dense_pairs(d, A, P, dn, min_gap=p["dense_gap"], per_anchor=p["dense_per_anchor"], min_overlap=p["dense_overlap"]); res["dense_pairs"] = int(len(dp))
        for outer in range(p["dense_outer"]):
            tau = (0.08, 0.06, 0.05, 0.05, 0.05)[min(outer, 4)]; de, st = pf.dense_edges(dn, A, dp, P, tau=tau, scale=p["dense_info_scale"])
            if de is None: break
            res["dense"].append(dict(iteration=outer, tau_m=tau, pairs_used=len(st), median_abs_residual_cm=round(float(np.median([s["med_r_cm"] for s in st])), 2)))
            P = pf.gn(P, [odo, loops, de], **pri)
            log(f"dense {outer}: {len(st)} of {len(dp)} pairs used, median |r| {res['dense'][-1]['median_abs_residual_cm']} cm")
    sec["dense"] = time.time() - t1

    def moved(Pa, Pb):
        m = np.linalg.norm(Pa[:, :3, 3] - Pb[:, :3, 3], axis=1); r = pf.rot_deg(np.swapaxes(Pa[:, :3, :3], 1, 2) @ Pb[:, :3, :3])
        return dict(median_cm=round(100 * float(np.median(m)), 1), p90_cm=round(100 * float(np.percentile(m, 90)), 1), max_cm=round(100 * float(m.max()), 1),
                    rot_median_deg=round(float(np.median(r)), 2), rot_max_deg=round(float(r.max()), 2))
    res["moved_vs_engine_poses"] = moved(P, P_fix); res["moved_by_dense_stage"] = moved(P, PA_)
    if edges:                                                       # how well the final poses agree with the feature edges (precision proxy)
        ii, jj = np.array([e["i"] for e in edges]), np.array([e["j"] for e in edges]); Z = np.array([e["T"] for e in edges])
        E = pf.inv(Z) @ pf.inv(P[ii]) @ P[jj]; c = np.array([e["st"].get("centroid_z", 1.5) for e in edges])
        dt = np.linalg.norm(E[:, :3, 3] + E[:, :3, 2] * c[:, None] - np.array([0, 0, 1.0]) * c[:, None], axis=1); dr = pf.rot_deg(E[:, :3, :3])
        res["edges_vs_final_poses"] = dict(shift_cm_pct_50_90=[round(100 * float(x), 1) for x in np.percentile(dt, [50, 90])], rot_deg_pct_50_90=[round(float(x), 2) for x in np.percentile(dr, [50, 90])],
                                           consistent_pct=round(100 * float(((dt < 0.05) & (dr < 2.0)).mean()), 1))
    np.save(os.path.join(out, "poses.npy"), P); sec["total"] = time.time() - T0
    res["runtime_s"] = {k: round(v, 1) for k, v in sec.items()}
    if evaluate:
        for nm, PP in (("before", P_fix), ("after", P)):
            c = s2c.driftcurve(d, PP); c2 = s2c.driftcurve(d, PP, step=7, seed=3)
            res["drift_" + nm] = dict(score=s2c.drift_score(c), curve=c, score_other_sample=s2c.drift_score(c2), curve_other_sample=c2)
            log(f"{nm}: {res['drift_' + nm]['score']}  {[(x['gap_s'], x['med_cm']) for x in c]}")
    json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), indent=1, default=float)
    log(f"done: {res['runtime_s']}")
    return P, res


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    if len(a) < 2: print(__doc__); sys.exit(1)
    run(a[0], a[1], reuse="--reuse" in sys.argv, use_feat="--no-features" not in sys.argv, use_dense="--no-dense" not in sys.argv, evaluate="--eval" in sys.argv)
