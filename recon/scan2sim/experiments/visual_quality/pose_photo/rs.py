"""다음 후보: 롤링 셔터 (+ 시각 어긋남). 화소 줄 v 는 t_k + τ (v/1440 - 0.5) + t0 에 찍힘 → 화소 밀림 δp = (τ (v/1440 - 0.5) + t0) · ṗ
(ṗ = 그 바닥 점이 그 순간 화면에서 움직이는 속도, 화소/초, 주행 기록 60 Hz 의 앞뒤 자세로 셈).  τ, t0 에 선형 → intrinsics.py 와 같은 반 나눔 평가.
    python rs.py <m_base.pkl>      → <WORK>/rs_fit.json  (모형: rs, t0, rs+t0, f only, f+rs+t0)"""
import sys, json, pickle
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import common as cm, floorlib as lib, intrinsics as it, solve

C = np.eye(4)                           # odometry.csv 자세는 이미 카메라 광학 → 세계 (stray.py 머리말). 바꿀 축 없음 — check_convention 으로 확인

def odo_poses(od):
    T = np.tile(np.eye(4), (len(od), 1, 1)); T[:, :3, :3] = Rot.from_quat(od[:, 5:9]).as_matrix(); T[:, :3, 3] = od[:, 2:5]; return T

def check_convention(d, Tod):
    """주행 기록 상대 자세 (광학으로 바꾼 것) 가 엔진의 ARKit 자세 (P_raw) 상대 자세와 같은지"""
    P = d["P_raw"]; row = d["row"]; err = []
    for k in range(0, len(P) - 5, 97):
        j = k + 5; A = np.linalg.inv(P[k]) @ P[j]; B = C @ np.linalg.inv(Tod[row[k]]) @ Tod[row[j]] @ C
        err.append((np.degrees(np.arccos(np.clip((np.trace(A[:3, :3].T @ B[:3, :3]) - 1) / 2, -1, 1))), np.linalg.norm(A[:3, 3] - B[:3, 3]) * 100))
    return np.array(err)

def flow(st, k, x, Tod, row, t_od):
    """텍셀 자리 x 의 바닥 점이 사진 k 에서 움직이는 화소 속도 (n×2, 화소/초)"""
    import vt
    p_ = st["p"]
    # 텍셀 → 씬 3D 점 (homography 의 A 행렬과 같은 식)
    e1, e2 = vt.plane_axes(p_); ts = vt.CELL / vt.TPC; Hh = st["ch"]["ny"] * vt.TPC
    o = p_["n"] * p_["d"] + e1 * st["ch"]["x0"] + e2 * (st["ch"]["y0"] + Hh * ts)
    X = o + np.outer(x[:, 0] * ts + ts / 2, e1) - np.outer(x[:, 1] * ts + ts / 2, e2)
    Pk = st["cam"]["T"][k]; r = int(row[k]); r0, r1 = max(r - 1, 0), min(r + 1, len(Tod) - 1)
    fx, fy, cx, cy = st["cam"]["Kf"][k]; out = []
    for rr in (r0, r1):
        P = Pk @ C @ np.linalg.inv(Tod[r]) @ Tod[rr] @ C
        Xc = (X - P[:3, 3]) @ P[:3, :3]; out.append(np.stack([fx * Xc[:, 0] / Xc[:, 2] + cx, fy * Xc[:, 1] / Xc[:, 2] + cy], 1))
    return (out[1] - out[0]) / (t_od[r1] - t_od[r0])

def main(path):
    import s2c, vtc
    st = lib.load(); m = pickle.load(open(path, "rb")); d = s2c.load(cm.job()); od = d["odometry"]; Tod = odo_poses(od)
    e = check_convention(d, Tod); print("convention check (deg, cm) median", np.median(e, 0).round(3), "max", e.max(0).round(3))
    row = vtc.cameras(cm.job())["row"]; W, fbar = it.windows(st, m); g, _ = cm.good_pairs(m)
    for key, w in W.items():
        a, b = key
        L = [e_ for e_ in m["pairs"] if (e_["a"], e_["b"]) == key][0]["loc"]; x = L[:, :2] - 0.5; cols = []
        for k, sgn in ((a, -1), (b, 1)):
            fl = flow(st, k, x, Tod, row, od[:, 0]); _, Jm = it.proj(st, k, x); p = w["pa"] if k == a else w["pb"]
            Brs = fl * (p[:, 1:2] / 1440 - 0.5); Bt0 = fl
            cols.append(sgn * np.stack([np.linalg.solve(Jm, Brs[..., None])[..., 0], np.linalg.solve(Jm, Bt0[..., None])[..., 0]], -1))
        w["G"] = np.concatenate([w["G"], cols[0] + cols[1]], -1)          # 열 6 = τ, 7 = t0
    names = it.PARAMS + ["tau", "t0"]
    models = {"rs": ["tau"], "t0": ["t0"], "rs+t0": ["tau", "t0"], "f only": ["s"], "f+rs+t0": ["s", "tau", "t0"], "fconst+rs+t0": ["s", "tau", "t0"]}
    fixed = {"fconst+rs+t0": {"beta": -1.0}}
    halves = {"A": solve.split_keys(list(g), "A"), "B": solve.split_keys(list(g), "B")}; out = {}
    for nm, pn in models.items():
        cl = [names.index(p) for p in pn]; r = {}
        for tr, te in (("A", "B"), ("B", "A")):
            th = it.fit_model(W, halves[tr], cl, False, fixed=fixed.get(nm, {})); ev = it.evaluate(W, halves[te], cl, th, False, fixed.get(nm, {}))
            thw = it.fit_model(W, halves[tr], cl, True, fixed=fixed.get(nm, {})); evw = it.evaluate(W, halves[te], cl, thw, True, fixed.get(nm, {}))
            r[f"{tr}->{te}"] = dict(theta={p: float(t) for p, t in zip(pn, th)}, held_pair=ev[0], theta_within={p: float(t) for p, t in zip(pn, thw)}, held_within=evw[1])
        out[nm] = r; print(nm, json.dumps(r), flush=True)
    json.dump(dict(convention_deg_cm=np.median(e, 0).tolist(), models=out), open(cm.work("rs_fit.json"), "w"), indent=1)

if __name__ == "__main__":
    main(sys.argv[1])
