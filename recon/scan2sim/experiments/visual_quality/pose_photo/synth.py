"""부호 · 약속 확인: 모든 키프레임 자세를 아는 양 (매끈한 평면 이동 + 법선 축 회전) 만큼 흔든 뒤
 (1) 다시 잰 쌍 이동이 모형 err_b - err_a 만큼 바뀌는지, (2) 풀이가 흔든 양을 되찾는지, (3) 되찾은 고침을 적용하면 사진이 다시 맞는지.
    python synth.py <base_measure.pkl>      (결과: <WORK>/synth.json)"""
import sys, json, pickle, time
import numpy as np
import common as cm, floorlib as lib, measure, solve

def main(base):
    t0 = time.time(); st0 = lib.load(); P = cm.poses_current(); N = len(P); mb = pickle.load(open(base, "rb"))
    rng = np.random.default_rng(7)
    tt = np.cumsum(rng.normal(0, 0.003, (N, 2)), 0); tt -= tt.mean(0); tt *= 0.05 / np.median(np.linalg.norm(tt, axis=1))   # 가운데값 5 cm
    th = np.cumsum(rng.normal(0, np.radians(0.03), N)); th -= th.mean(); th *= np.radians(0.5) / np.median(np.abs(th))       # 가운데값 0.5도
    Tsc = cm.T_scene(); Ps = np.einsum("ij,njk->nik", Tsc, P); c2 = cm.cam_centres_plane(st0, Ps)
    Pp = np.einsum("ij,njk->nik", np.linalg.inv(Tsc), np.stack([cm.E_matrix(st0, tt[k], th[k], c2[k]) @ Ps[k] for k in range(N)]))
    np.save(cm.work("synth_poses.npy"), Pp)
    mp = measure.run(cm.work("m_synth.pkl"), Pp, st=lib.load())
    # (1) 측정 변화 = 모형 예측?
    gb, _ = cm.good_pairs(mb); gp, _ = cm.good_pairs(mp); err = []; chg = []
    for k, e in gp.items():
        if k not in gb: continue
        X = cm.texel_to_plane(st0, *gb[k]["cen"]); a, b = k
        pred = (tt[b] + th[b] * cm.J @ (X - c2[b])) - (tt[a] + th[a] * cm.J @ (X - c2[a]))
        obs = cm.dtex_to_plane(e["d"]) - cm.dtex_to_plane(gb[k]["d"]); err.append(np.linalg.norm(obs - pred) * 100); chg.append(np.linalg.norm(pred) * 100)
    out = dict(injected=dict(t_med_cm=5.0, th_med_deg=0.5), change_pred_cm=cm.stats_cm(chg), change_obs_minus_pred_cm=cm.stats_cm(err))
    # 같은 부호를 뒤집은 모형으로 견줘 봄 (약속이 틀렸다면 이쪽이 작아야)
    err_flip = []
    for k, e in gp.items():
        if k not in gb: continue
        X = cm.texel_to_plane(st0, *gb[k]["cen"]); a, b = k
        pred = (tt[b] + th[b] * cm.J @ (X - c2[b])) - (tt[a] + th[a] * cm.J @ (X - c2[a]))
        err_flip.append(np.linalg.norm(cm.dtex_to_plane(e["d"]) - cm.dtex_to_plane(gb[k]["d"]) + pred) * 100)
    out["change_obs_plus_pred_cm (wrong sign)"] = cm.stats_cm(err_flip)
    # (2) 되찾기: 흔든 자료로 푼 고침 - 흔들기 전 자료로 푼 고침 ≈ 흔든 양 (사진이 있는 키프레임에서)
    for yaw in (False, True):
        t1, h1, _ = solve.solve(st0, mp, Pp, yaw=yaw); t0_, h0, _ = solve.solve(st0, mb, P, yaw=yaw)
        ks = sorted(set(k for e in gp.values() for k in (e["a"], e["b"])))
        dt = (t1 - t0_)[ks] - tt[ks]; dt -= np.median(dt, 0)
        out[f"recover_yaw{int(yaw)}"] = dict(t_err_cm=cm.stats_cm(np.linalg.norm(dt, axis=1) * 100), t_injected_cm=cm.stats_cm(np.linalg.norm(tt[ks] - np.median(tt[ks], 0), axis=1) * 100),
                                            th_err_deg=float(np.degrees(np.median(np.abs((h1 - h0)[ks] - th[ks] - np.median((h1 - h0)[ks] - th[ks]))))) if yaw else None)
    # (3) 흔든 자세를 고친 뒤 다시 재면 쌍 이동이 0 근처?
    t1, h1, _ = solve.solve(st0, mp, Pp, yaw=True); Pc, _ = cm.apply_correction(st0, Pp, t1, h1)
    mc = measure.run(cm.work("m_synth_fixed.pkl"), Pc, st=lib.load(), windows=False); gc, _ = cm.good_pairs(mc)
    out["synth_before_cm"] = cm.stats_cm([np.linalg.norm(e["d"]) * lib.CM for e in gp.values()])
    out["synth_after_fix_cm"] = cm.stats_cm([np.linalg.norm(e["d"]) * lib.CM for e in gc.values()])
    out["secs"] = round(time.time() - t0, 1)
    json.dump(out, open(cm.work("synth.json"), "w"), indent=1, ensure_ascii=False); print(json.dumps(out, indent=1, ensure_ascii=False))

if __name__ == "__main__":
    main(sys.argv[1])
