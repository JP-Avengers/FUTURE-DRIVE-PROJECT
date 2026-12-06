import os
import sys, time, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
import numpy as np, cv2, pf_pairs as pp, pf_graph as pg, pf_run as pr, pf_eval as pe, pf_refine as rf
d = s2c.load(s2c.LAB); t = d["t"]; R = pickle.load(open("pairs_lab_v1.pkl", "rb")); F = list(np.load("feat_lab.npz", allow_pickle=True)["F"]); Dall = pr.load_depths(d)
acc = [r for r in R if pr.accept(r, pr.CRIT)]; print("accepted", len(acc)); K = d["K"]; t0 = time.time(); out = []
for mode in ("both", "feat", "dense"):
    S = []; t0 = time.time()
    for r in acc[:150]:
        i, j = r["i"], r["j"]; ia, ib = pp.match(F[i], F[j]); 
        # recover inlier matches (same as in eval): use stored Xi/Xj to find them
        e = np.linalg.norm(F[j]["X"][ib] @ r["T"][:3, :3].T + r["T"][:3, 3] - F[i]["X"][ia], axis=1); thr = 0.015 + 0.015 * np.maximum(F[j]["X"][ib][:, 2], F[i]["X"][ia][:, 2]); inl = e < thr
        fi = dict(xy=F[i]["xy"][ia][inl], X=F[i]["X"][ia][inl].astype(float)); fj = dict(xy=F[j]["xy"][ib][inl], X=F[j]["X"][ib][inl].astype(float))
        T, H, st = rf.refine(r["T"], fi, fj, d["Kfull"][i] * 0.5, d["Kfull"][j] * 0.5, Dall[i], Dall[j], K, use_dense=mode != "feat", use_feat=mode != "dense")
        if T is None: S.append(None); continue
        a0 = pp.dense_check(Dall[j], Dall[i], r["T"], K); a1 = pp.dense_check(Dall[j], Dall[i], T, K)
        S.append((a0["med"] * 100, a1["med"] * 100, a0["agree"], a1["agree"], st["moved_cm"], st["moved_deg"], st.get("feat_px", 0)))
    ok = np.array([s for s in S if s is not None]); print(mode, "refined", len(ok), "/", len(S), "time/pair", (time.time() - t0) / len(S))
    print("   dense med cm before/after (median over pairs)", np.median(ok[:, 0]).round(2), np.median(ok[:, 1]).round(2), "agree", np.median(ok[:, 2]).round(3), np.median(ok[:, 3]).round(3), "moved cm p50/p90", np.percentile(ok[:, 4], [50, 90]).round(2), "deg", np.percentile(ok[:, 5], [50, 90]).round(2), "feat px", np.median(ok[:, 6]).round(2))
