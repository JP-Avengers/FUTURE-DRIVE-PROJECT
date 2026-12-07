"""바닥 사진 어긋남: 고치기 전 / 뒤, 반으로 나눈 쌍 (A 로 풀고 B 에서 재기, 그 반대) — 모두 사진을 다시 펴서 새로 잼.
    python run_floor.py <base_measure.pkl> [sig_step_cm,... 기본 0.1,0.3,1.0]
결과: <WORK>/floor_eval.json, 고친 자세 <WORK>/poses_<이름>.npy"""
import sys, json, time, pickle
import numpy as np
import common as cm, floorlib as lib, measure, solve

def mags(g, keys=None):
    return [np.linalg.norm(e["d"]) * lib.CM for k, e in g.items() if keys is None or k in keys]

def main(base, sigs):
    st = lib.load(); P = cm.poses_current(); mb = pickle.load(open(base, "rb")); gb, _ = cm.good_pairs(mb)
    A, B = set(solve.split_keys(list(gb), "A")), set(solve.split_keys(list(gb), "B"))
    out = dict(base=dict(all=cm.stats_cm(mags(gb)), A=cm.stats_cm(mags(gb, A)), B=cm.stats_cm(mags(gb, B))), runs=[])
    print("base", out["base"])
    for yaw in (False, True):
        for sig in sigs:
            for part in ("all", "A", "B"):
                t0 = time.time(); keys = None if part == "all" else sorted(A if part == "A" else B); held = None if part == "all" else (B if part == "A" else A)
                t, th, info = solve.solve(st, mb, P, keys, yaw, sig, log=lambda s: None); ts = time.time() - t0
                Pm, _ = cm.apply_correction(st, P, t, th); name = f"{'yaw' if yaw else 'xy'}_s{sig}_{part}"; np.save(cm.work(f"poses_{name}.npy"), Pm)
                pred = [np.linalg.norm(solve.predict(st, P, t, th, gb[k])) * 100 for k in (held if held else gb)]
                ma = measure.run(None, Pm, st=lib.load(), windows=False, log=lambda s: None); ga, _ = cm.good_pairs(ma)
                r = dict(name=name, yaw=yaw, sig_step_cm=sig, solved_on=part, solve_s=round(ts, 2), measure_s=round(ma["secs"], 1),
                         after_all_good=cm.stats_cm(mags(ga)), after_on_base_keys=cm.stats_cm(mags(ga, set(gb))),
                         base_keys_lost=len(set(gb) - set(ga)), predicted=cm.stats_cm(pred), info=info)
                if held:
                    r["heldout"] = dict(before=cm.stats_cm(mags(gb, held)), after=cm.stats_cm(mags(ga, held)), lost=len(held - set(ga)))
                    r["train"] = dict(before=cm.stats_cm(mags(gb, set(keys))), after=cm.stats_cm(mags(ga, set(keys))))
                move = np.linalg.norm(t, axis=1) * 100; r["move_all_kf_cm"] = cm.stats_cm(move)
                out["runs"].append(r); print(name, "after", r["after_all_good"], "held", r.get("heldout"), "pred", r["predicted"], flush=True)
                json.dump(out, open(cm.work("floor_eval.json"), "w"), indent=1, ensure_ascii=False)

if __name__ == "__main__":
    main(sys.argv[1], [float(s) for s in (sys.argv[2] if len(sys.argv) > 2 else "0.1,0.3,1.0").split(",")])
