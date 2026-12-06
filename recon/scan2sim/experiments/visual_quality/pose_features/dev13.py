import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr, pf_eval as pe, pf_refine as rf
d = s2c.load(s2c.LAB); t = d["t"]; tt = t - t[0]; F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); Dall = pr.load_depths(d); K = d["K"]; N = len(t); P = d["P_raw"]
t0 = time.time(); out = {}
for gap in (2, 6):
    pairs = [(k, k + gap) for k in range(0, N - gap)]; Fok = [f if f is not None else dict(xy=np.zeros((0, 2), np.float32), X=np.zeros((0, 3), np.float32), des=np.zeros((0, 128), np.uint8), sz=np.zeros(0, np.float32)) for f in F]
    R = pr.eval_pairs(d, Fok, P, pairs, Dall, guided=True, gate=0.25); e0 = dict(xy=np.zeros((0, 2)), X=np.zeros((0, 3))); S = []
    for r in R:
        i, j = r["i"], r["j"]; T0 = pp.se3_inv(P[i]) @ P[j]; usef = r.get("ninl", 0) >= 12
        fi = dict(xy=r["xyi"].astype(float), X=r["Xi"].astype(float)) if usef else e0; fj = dict(xy=r["xyj"].astype(float), X=r["Xj"].astype(float)) if usef else e0
        T, H, st = rf.refine(T0, fi, fj, d["Kfull"][i] * 0.5, d["Kfull"][j] * 0.5, Dall[i], Dall[j], K, use_feat=usef, near0=0.12, max_move=(0.3, 10.0))
        a0 = pp.dense_check(Dall[j], Dall[i], T0, K)
        if T is None: S.append(dict(i=i, j=j, ok=False, ninl=r.get("ninl", 0), med0=a0["med"])); continue
        a1 = pp.dense_check(Dall[j], Dall[i], T, K); S.append(dict(i=i, j=j, ok=True, T=T, H=H, T0=T0, ninl=r.get("ninl", 0) if usef else 0, moved_cm=st["moved_cm"], moved_deg=st["moved_deg"], med0=a0["med"], med1=a1["med"], agree=a1["agree"], ov=a1["ov"]))
    out[gap] = S; ok = [s for s in S if s["ok"]]; mv = np.array([s["moved_cm"] for s in ok]); md = np.array([s["moved_deg"] for s in ok])
    print(f"gap {gap}: {len(ok)}/{len(S)} refined, with features {sum(1 for s in ok if s['ninl'] >= 12)}; VO vs ARKit: cm pct50/90/99/max {np.percentile(mv, [50, 90, 99, 100]).round(2)} deg {np.percentile(md, [50, 90, 99, 100]).round(2)}; {time.time() - t0:.0f}s", flush=True)
    big = [s for s in ok if s["moved_cm"] > 3.0 and s["agree"] > 0.7]; print("   VO-ARKit > 3 cm (agree>0.7):", len(big), [(s["i"], round(float(tt[s["i"]]), 0), round(s["moved_cm"], 1), s["ninl"]) for s in big[:60]])
pickle.dump(out, open("vo_lab.pkl", "wb"))
