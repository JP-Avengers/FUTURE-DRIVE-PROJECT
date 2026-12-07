"""색 카메라 내부 값 오차가 바닥 사진 어긋남을 설명하나 (측정만).
    python intrinsics.py table <m_base.pkl>      1. 작은 창의 이동 ↔ 그 바닥 점이 두 사진에서 놓인 자리 (주점에서의 반지름) 구간 표
    python intrinsics.py fit   <m_base.pkl>      2. 모형 맞추기: 쌍 반으로 맞추고 나머지 반에서 잼 (양쪽 방향) → <WORK>/intr_fit.json
모형: 사진을 펼 때는 이상적인 핀홀 (프레임마다의 Kf) 로 봄. 실제 카메라는
    p_obs = [fx(1+s+β(fx_k-f̄)/fx) · x (1 + k1 r² + k2 r⁴) + cx + dcx, (y 도 같게)]      (x, y = 이상적 정규 좌표, r² = x² + y²)
→ 화소 밀림 δp = B(x, y) θ (1차, θ 에 선형).  바닥 점 X 가 사진 k 에서 밀려 놓이는 양 err_k(X) = J_k(X)^-1 δp  (J = 텍셀 → 화소 호모그래피 야코비안)
→ 창 이동 d(X) ≈ err_b(X) - err_a(X)   (pose_photo 에서 확인한 약속: d = err_b - err_a).
평가 두 가지
  (A) 쌍 전체: 쌍 이동 d_ab (4.88 cm 의 그것) 를 내부 값만으로 설명 — 쌍마다 따로 두는 것 없음
  (B) 쌍 안: 쌍마다 상수 (자세 몫) 를 빼고 남는 자리별 변화 (0.74 cm 의 그것) 를 설명"""
import sys, json, pickle
import numpy as np
import common as cm, floorlib as lib, vt, solve

PARAMS = ["k1", "k2", "s", "dcx", "dcy", "beta"]
MODELS = {"k1": ["k1"], "k1+k2": ["k1", "k2"], "k1+k2+f": ["k1", "k2", "s"], "k1+k2+f+pp": ["k1", "k2", "s", "dcx", "dcy"],
          "k1+k2+f+pp+fvar": ["k1", "k2", "s", "dcx", "dcy", "beta"], "f only": ["s"], "pp only": ["dcx", "dcy"], "fvar only": ["beta"],
          "f+fvar": ["s", "beta"], "fconst": ["s"], "fconst+k1+k2": ["k1", "k2", "s"]}
FIXED = {"fconst": {"beta": -1.0}, "fconst+k1+k2": {"beta": -1.0}}       # fconst: 프레임마다의 초점 거리 변화를 믿지 않고 한 값 f̄(1+s) 로 둠

def reliable(e, c_cal):
    L = e["loc"]; SDMAX = 0.25 / lib.CM; out = np.zeros(len(L), bool)
    for i in range(len(L)):
        if L[i, 2] <= 0: continue
        Cx = np.array([[L[i, 11], L[i, 12]], [L[i, 12], L[i, 13]]]); _, sd, _ = cm.covx(Cx, L[i, 8], c_cal)
        out[i] = sd.max() <= SDMAX and L[i, 10] >= cm.GATE[2] and np.linalg.norm(L[i, 3:5] - e["d"]) < 4.9
    return out

def proj(st, k, x):
    """텍셀 자리들 (n×2) → 사진 k 의 화소 (n×2), 야코비안 (n×2×2, 화소/텍셀)"""
    H = vt.homography(st["p"], st["ch"], st["cam"]["T"][k], st["cam"]["Kf"][k]); X = np.c_[x, np.ones(len(x))] @ H.T
    w = X[:, 2:3]; p = X[:, :2] / w
    Jm = (H[None, :2, :2] - p[:, :, None] * H[None, 2:3, :2]) / w[:, :, None]; return p, Jm

def design(st, k, x, fbar):
    """사진 k 에서 텍셀 x 에 놓인 바닥 점: 내부 값 θ (PARAMS 순서) 한 단위당 텍셀 밀림 (n×2×6), 화소 자리, 정규 반지름"""
    fx, fy, cx, cy = st["cam"]["Kf"][k]; p, Jm = proj(st, k, x)
    xn, yn = (p[:, 0] - cx) / fx, (p[:, 1] - cy) / fy; r2 = xn ** 2 + yn ** 2
    B = np.zeros((len(x), 2, 6))
    B[:, 0, 0], B[:, 1, 0] = fx * xn * r2, fy * yn * r2
    B[:, 0, 1], B[:, 1, 1] = fx * xn * r2 ** 2, fy * yn * r2 ** 2
    B[:, 0, 2], B[:, 1, 2] = fx * xn, fy * yn
    B[:, 0, 3], B[:, 1, 4] = 1.0, 1.0
    B[:, 0, 5], B[:, 1, 5] = (fx - fbar) * xn, (fy - fbar) * yn
    return np.linalg.solve(Jm, B), p, np.sqrt(r2)

def windows(st, m):
    """쓸 수 있는 쌍마다: 믿을 창의 자리 · 이동 (텍셀), 설계 행렬 G = G_b - G_a, 화소 반지름"""
    g, c_cal = cm.good_pairs(m); fbar = float(np.mean([st["cam"]["Kf"][k][0] for k in st["all"]])); out = {}
    for key, e in g.items():
        L = e["loc"]
        if len(L) == 0: continue
        rel = reliable(e, c_cal)
        x = L[:, :2] - 0.5; Ga, pa, ra = design(st, e["a"], x, fbar); Gb, pb, rb = design(st, e["b"], x, fbar)
        ca, cb = np.array(st["cam"]["Kf"][e["a"]][2:]), np.array(st["cam"]["Kf"][e["b"]][2:])
        out[key] = dict(rel=rel, d=L[:, 3:5], dpair=e["d"], G=Gb - Ga, Ra=np.linalg.norm(pa - ca, axis=1), Rb=np.linalg.norm(pb - cb, axis=1), ra=ra, rb=rb, pa=pa, pb=pb)
    return out, fbar

def table(path):
    st = lib.load(); W, _ = windows(st, pickle.load(open(path, "rb"))); rows = []
    for key, w in W.items():
        r = w["rel"]
        if r.sum() < 3: continue
        dm = w["d"][r].mean(0)
        for i in np.nonzero(r)[0]:
            rows.append((w["Ra"][i], w["Rb"][i], np.linalg.norm(w["d"][i]) * lib.CM, np.linalg.norm(w["d"][i] - dm) * lib.CM))
    R = np.array(rows); out = dict(windows=len(R))
    def binned(v, edges, name):
        t = []
        for lo, hi in zip(edges[:-1], edges[1:]):
            s = (v >= lo) & (v < hi)
            if s.sum() >= 20: t.append(dict(bin=f"{lo:.0f}-{hi:.0f}", n=int(s.sum()), shift_med_cm=round(float(np.median(R[s, 2])), 2), shift_p90_cm=round(float(np.percentile(R[s, 2], 90)), 2), within_med_cm=round(float(np.median(R[s, 3])), 2), within_p90_cm=round(float(np.percentile(R[s, 3], 90)), 2)))
        out[name] = t
    binned(np.maximum(R[:, 0], R[:, 1]), [0, 200, 400, 600, 800, 1000, 1300], "max_radius_px")
    binned(np.minimum(R[:, 0], R[:, 1]), [0, 200, 400, 600, 800, 1000, 1300], "min_radius_px")
    binned(np.abs(R[:, 0] - R[:, 1]), [0, 100, 200, 300, 400, 600, 1000], "radius_difference_px")
    out["corr_spearman"] = {}
    from scipy.stats import spearmanr
    for nm, v in (("max_r", np.maximum(R[:, 0], R[:, 1])), ("abs_dr", np.abs(R[:, 0] - R[:, 1]))):
        out["corr_spearman"][nm] = dict(shift=round(float(spearmanr(v, R[:, 2])[0]), 3), within=round(float(spearmanr(v, R[:, 3])[0]), 3))
    print(json.dumps(out, indent=1)); json.dump(out, open(cm.work("intr_table.json"), "w"), indent=1)

def fixed_part(w, fixed):
    out = np.zeros(w["d"].shape)
    for p, v in fixed.items(): out = out + w["G"][:, :, PARAMS.index(p)] * v
    return out

def fit_model(W, keys, cols, within, huber=2.0, iters=8, fixed={}):
    """창 행들로 θ 맞추기 (쌍마다 무게 합 1, Huber, 척도 텍셀). within: 쌍마다 평균을 빼고 맞춤"""
    A, y, wts, own = [], [], [], []
    for key in keys:
        if key not in W: continue
        w = W[key]; r = w["rel"]
        if r.sum() < 3: continue
        G = w["G"][r][:, :, cols]; d = w["d"][r] - fixed_part(w, fixed)[r]
        if within: G = G - G.mean(0); d = d - d.mean(0)
        A.append(G.reshape(-1, len(cols))); y.append(d.reshape(-1)); wts.append(np.full(2 * r.sum(), 1.0 / r.sum()))
    A, y, wts = np.vstack(A), np.concatenate(y), np.concatenate(wts); hw = np.ones(len(y))
    for _ in range(iters):
        sw = np.sqrt(wts * hw); th = np.linalg.lstsq(A * sw[:, None], y * sw, rcond=None)[0]
        res = np.abs(y - A @ th); hw = np.where(res <= huber, 1.0, huber / np.maximum(res, 1e-9))
    return th

def evaluate(W, keys, cols, th, within, fixed={}):
    """(A) 쌍 이동 |d_ab - 예측의 쌍 평균| (cm), (B) 쌍 안 창 잔차 (cm)"""
    pairs, wins = [], []
    for key in keys:
        if key not in W: continue
        w = W[key]; pred = w["G"][:, :, cols] @ th + fixed_part(w, fixed)           # 모든 창 자리 (믿을 것 아닌 창도 예측에는 씀)
        if not within: pairs.append(np.linalg.norm(w["dpair"] - pred.mean(0)) * lib.CM)
        r = w["rel"]
        if r.sum() >= 3:
            d = w["d"][r] - w["d"][r].mean(0); q = pred[r] - pred[r].mean(0); wins += list(np.linalg.norm(d - q, axis=1) * lib.CM)
    return cm.stats_cm(pairs) if not within else None, cm.stats_cm(wins)

def corner_px(th, names, fbar):
    v = dict(zip(names, th)); xn, yn = 960 / fbar, 720 / fbar; r = np.hypot(xn, yn)
    rad = fbar * r * (v.get("k1", 0) * r ** 2 + v.get("k2", 0) * r ** 4); return float(rad), float(fbar * r * v.get("s", 0))

def fit(path):
    st = lib.load(); m = pickle.load(open(path, "rb")); W, fbar = windows(st, m); g, _ = cm.good_pairs(m)
    halves = {"A": solve.split_keys(list(g), "A"), "B": solve.split_keys(list(g), "B")}
    z = np.zeros(6); out = dict(fbar=fbar, before={}, models={})
    for h, ks in halves.items():
        out["before"][h] = dict(pair=evaluate(W, ks, [0], np.zeros(1), False)[0], within=evaluate(W, ks, [0], np.zeros(1), True)[1])
    out["before"]["all"] = dict(pair=evaluate(W, list(g), [0], np.zeros(1), False)[0], within=evaluate(W, list(g), [0], np.zeros(1), True)[1])
    for name, pn in MODELS.items():
        cols = [PARAMS.index(p) for p in pn]; res = {}
        for within in (False, True):
            tag = "B_within" if within else "A_pair"; res[tag] = {}
            for tr, te in (("A", "B"), ("B", "A")):
                fx_ = FIXED.get(name, {}); th = fit_model(W, halves[tr], cols, within, fixed=fx_); ev = evaluate(W, halves[te], cols, th, within, fx_)
                res[tag][f"{tr}->{te}"] = dict(theta={p: float(t) for p, t in zip(pn, th)}, corner_radial_px=round(corner_px(th, pn, fbar)[0], 2), corner_focal_px=round(corner_px(th, pn, fbar)[1], 2),
                                              held=ev[0] if not within else ev[1], held_within=ev[1])
            fx_ = FIXED.get(name, {}); th = fit_model(W, list(g), cols, within, fixed=fx_); ev = evaluate(W, list(g), cols, th, within, fx_)
            res[tag]["all"] = dict(theta={p: float(t) for p, t in zip(pn, th)}, corner_radial_px=round(corner_px(th, pn, fbar)[0], 2), corner_focal_px=round(corner_px(th, pn, fbar)[1], 2), fit=ev[0] if not within else ev[1])
        out["models"][name] = res
        print(name, json.dumps({t: {k: (v["held"] if "held" in v else v["fit"], v["theta"], v["corner_radial_px"]) for k, v in r_.items()} for t, r_ in res.items()}), flush=True)
    print("before", json.dumps(out["before"]))
    json.dump(out, open(cm.work("intr_fit.json"), "w"), indent=1)

if __name__ == "__main__":
    {"table": table, "fit": fit}[sys.argv[1]](sys.argv[2])
