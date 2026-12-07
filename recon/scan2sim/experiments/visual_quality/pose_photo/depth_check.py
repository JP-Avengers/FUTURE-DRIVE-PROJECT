"""깊이 일관성 잣대 (s2c 공통 지표): 시간 차별 어긋남 driftcurve / drift_score, 뚫고 본 정점 비율 violation_rate.
    python depth_check.py <poses_map.npy | current> <이름> [--mesh]
--mesh: 그 자세로 엔진의 메쉬 만들기를 다시 돌려 (<WORK>/mesh_<이름>/) 그 메쉬로 violation 을 잼 (pose_features/evaluate.py 와 같은 방식).
current: <job>/poses_override.npy 와 그것으로 만든 <job>/build/mesh_raw.ply.  결과: <WORK>/depth_<이름>.json"""
import sys, os, json, time
import numpy as np
import common as cm
import s2c

def main(src, name, mesh):
    t0 = time.time(); d = s2c.load(cm.job()); P = cm.poses_current() if src == "current" else np.load(src)
    c = cm.driftcurve(d, P); out = dict(name=name, drift_score=s2c.drift_score(c), drift_curve=c, drift_s=round(time.time() - t0, 1))
    print(name, out["drift_score"], [(x["gap_s"], x["pairs"], x["med_cm"]) for x in c], flush=True)
    out["violation_vs_job_mesh"] = s2c.violation_rate(d, d["mesh"], P)
    if mesh and src != "current":
        t1 = time.time(); ply = cm.build_mesh(d, P, cm.work(f"mesh_{name}")); out["mesh_build_s"] = round(time.time() - t1, 1)
        out["violation_own_mesh"] = s2c.violation_rate(d, ply, P)
    elif src == "current": out["violation_own_mesh"] = out["violation_vs_job_mesh"]
    out["secs"] = round(time.time() - t0, 1); print(json.dumps({k: v for k, v in out.items() if k != "drift_curve"}, ensure_ascii=False))
    json.dump(out, open(cm.work(f"depth_{name}.json"), "w"), indent=1, ensure_ascii=False)

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], "--mesh" in sys.argv)
