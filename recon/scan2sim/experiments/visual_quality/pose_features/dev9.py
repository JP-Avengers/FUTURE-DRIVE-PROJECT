import os
import sys, pickle, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c, pf_run as pr
d = s2c.load(s2c.LAB); t = d["t"] - d["t"][0]; R = pickle.load(open("pairs_lab_v2.pkl", "rb")); B = 60
for (a, b) in ((4, 6), (4, 7), (3, 6), (5, 6), (5, 7), (2, 4), (7, 8), (8, 9)):
    S = [r for r in R if int(t[r["i"]] // B) == a and int(t[r["j"]] // B) == b]; nm = np.array([r["nm"] for r in S]); ni = np.array([r.get("ninl", 0) for r in S])
    print(f"blocks {a}-{b}: cand {len(S)} matches p50/p90 {np.percentile(nm, [50, 90])} ninl p50/p90/max {np.percentile(ni, [50, 90, 100])} ninl>=12: {(ni >= 12).sum()}")
    fail = {}
    for r in S:
        if r.get("ninl", 0) < 12: continue
        for k, v in pr.CRIT.items():
            x = r.get(k, 0 if k in ("agree", "ov") else 9); bad = x < v if k in ("ninl", "hull", "spread", "agree", "ov") else x > v
            if bad: fail[k] = fail.get(k, 0) + 1
    print("    failures among ninl>=12:", fail)
    for r in sorted(S, key=lambda r: -r.get("ninl", 0))[:4]: print("    ", {k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if k not in ("T", "Xi", "Xj", "xyi", "xyj", "ok")})
