"""진단: 쌍 어긋남을 두 사진의 시간 차로 나눠 봄, 그리고 다른 자세 (엔진 보정만 P_fix · ARKit 그대로 P_raw) 로 잰 바닥 어긋남.
    python diag.py measure <이름> <poses_map.npy | fix | raw>   → <WORK>/m_<이름>.pkl
    python diag.py gaps <m_a.pkl> [<m_b.pkl> ...]               → 시간 차 구간별 가운데값 / 90% (cm), 각 pkl 의 쓸 수 있는 쌍
    python diag.py offset <m_base.pkl>                          → 사진 쪽 고정 밀림 하나로 설명되나 (반으로 나눠 시험)"""
import sys, pickle, json
import numpy as np
import common as cm, floorlib as lib, measure

GAPS = ((0, 10), (10, 60), (60, 240), (240, 1e9))

def gaps(paths):
    st = lib.load(); t = st["cam"]["t"]; out = {}
    for p in paths:
        g, _ = cm.good_pairs(pickle.load(open(p, "rb"))); row = {}
        for lo, hi in GAPS:
            v = [np.linalg.norm(e["d"]) * lib.CM for (a, b), e in g.items() if lo <= abs(t[a] - t[b]) < hi]
            row[f"{lo}-{hi if hi < 1e8 else 'inf'}s"] = cm.stats_cm(v)
        row["all"] = cm.stats_cm([np.linalg.norm(e["d"]) * lib.CM for e in g.values()]); out[p.replace("\\", "/").split("/")[-1]] = row
    print(json.dumps(out, indent=1)); return out

def offset(path):
    """사진 쪽 고정 밀림 하나 (카메라 방향 기준 앞 · 왼쪽 b) 로 쌍 어긋남이 설명되나: 쌍 반으로 b 를 맞추고 나머지 반에서 잼 (예측만)"""
    import solve
    st = lib.load(); P = cm.poses_current(); g, _ = cm.good_pairs(pickle.load(open(path, "rb")))
    Ps = np.einsum("ij,njk->nik", cm.T_scene(), P); e1, e2, n, _ = cm.plane(st); z = Ps[:, :3, 2]; psi = np.arctan2(z @ e2, z @ e1)
    R = lambda a: np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    def rows(keys): return np.vstack([R(psi[b]) - R(psi[a]) for a, b in keys]), np.concatenate([cm.dtex_to_plane(g[k]["d"]) for k in keys])
    for tr, te in (("A", "B"), ("B", "A")):
        A, y = rows(solve.split_keys(list(g), tr)); b = np.linalg.lstsq(A, y, rcond=None)[0]; A2, y2 = rows(solve.split_keys(list(g), te))
        print(tr, "->", te, "b (fwd, left) cm", np.round(b * 100, 2), "held before", cm.stats_cm(np.linalg.norm(y2.reshape(-1, 2), axis=1) * 100),
              "after", cm.stats_cm(np.linalg.norm((y2 - A2 @ b).reshape(-1, 2), axis=1) * 100))

if __name__ == "__main__":
    if sys.argv[1] == "offset": offset(sys.argv[2])
    elif sys.argv[1] == "measure":
        src = sys.argv[3]
        if src in ("fix", "raw"):
            import s2c; d = s2c.load(cm.job()); P = d["P_fix" if src == "fix" else "P_raw"]
        else: P = np.load(src)
        measure.run(cm.work(f"m_{sys.argv[2]}.pkl"), P, windows=False)
    else: gaps(sys.argv[2:])
