"""맞춘 내부 값으로 색 사진을 실제로 다시 펴고 (cv2.undistort: 맞춘 카메라 → 프레임마다의 Kf 핀홀) 같은 쌍 측정 (measure.py) 을 다시 돌림.
    python apply_intr.py <모형 이름> <A->B | B->A | all>       (intr_fit.json 의 A_pair 값을 씀)
A->B: 반 A 로 맞춘 값 → 반 B 쌍에서 잼 (풀이에 안 쓴 쌍).  결과: <WORK>/intr_apply.json 에 덧붙임
    python apply_intr.py depth <s>                             깊이 (256×192) 의 초점 거리를 (1+s) 배 했을 때 driftcurve — 깊이도 같은 오차를 갖나"""
import sys, os, json, pickle
import numpy as np, cv2
import common as cm, floorlib as lib, measure, solve, intrinsics as it

def photo_fn(st, theta, fbar):
    v = {p: theta.get(p, 0.0) for p in it.PARAMS}
    def photo(k):
        im = cv2.imread(os.path.join(lib.HERE, "frames", f"{k:05d}.png"))[:, :, ::-1]
        fx, fy, cx, cy = st["cam"]["Kf"][k]
        K0 = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
        fxt = fx * (1 + v["s"]) + v["beta"] * (fx - fbar); fyt = fy * (1 + v["s"]) + v["beta"] * (fy - fbar)
        K1 = np.array([[fxt, 0, cx + v["dcx"]], [0, fyt, cy + v["dcy"]], [0, 0, 1.0]])
        return np.ascontiguousarray(cv2.undistort(np.ascontiguousarray(im), K1, np.array([v["k1"], v["k2"], 0, 0]), None, K0))
    return photo

def main(model, which):
    fit = json.load(open(cm.work("intr_fit.json"))); theta = dict(fit["models"][model]["A_pair"][which]["theta"])
    theta.update(it.FIXED.get(model, {})); st = lib.load(); fbar = fit["fbar"]
    lib.photo = photo_fn(st, theta, fbar)
    mb = pickle.load(open(cm.work("m_base.pkl"), "rb")); gb, _ = cm.good_pairs(mb)
    ma = measure.run(cm.work(f"m_intr_{model.replace('+', '_').replace(' ', '_')}_{which.replace('->', '')}.pkl"), None, st=st, windows=False); ga, _ = cm.good_pairs(ma)
    mag = lambda g, ks=None: [np.linalg.norm(e["d"]) * lib.CM for k, e in g.items() if ks is None or k in ks]
    held = None if which == "all" else set(solve.split_keys(list(gb), which[-1]))
    r = dict(model=model, fitted_on=which, theta=theta, after_all=cm.stats_cm(mag(ga)), before_all=cm.stats_cm(mag(gb)), lost=len(set(gb) - set(ga)))
    if held: r.update(held_before=cm.stats_cm(mag(gb, held)), held_after=cm.stats_cm(mag(ga, held)), held_lost=len(held - set(ga)))
    print(json.dumps(r))
    p = cm.work("intr_apply.json"); allr = json.load(open(p)) if os.path.exists(p) else []
    allr.append(r); json.dump(allr, open(p, "w"), indent=1)

def depth(s):
    import s2c
    d = s2c.load(cm.job()); w, h, fx, fy, cx, cy = d["K"]; d["K"] = (w, h, fx * (1 + s), fy * (1 + s), cx, cy)
    c = s2c.driftcurve(d, cm.poses_current()); print(json.dumps(dict(s=s, score=s2c.drift_score(c), curve=[(x["gap_s"], x["med_cm"]) for x in c])))

if __name__ == "__main__":
    if sys.argv[1] == "depth": depth(float(sys.argv[2]))
    else: main(sys.argv[1], sys.argv[2])
