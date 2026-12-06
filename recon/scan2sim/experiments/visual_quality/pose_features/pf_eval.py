import os
import sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c

def alt_curve(d, P, offset=4, seed=1):
    """same metric as s2c.driftcurve but on other keyframes (offset) and other random pairs (seed) - held-out check against tuning to the official pairs"""
    N = len(d["t"]); ks = np.arange(offset, N, 8); fr = d["fr"]
    d2 = dict(d); d2["fr"] = dict(fr); d2["fr"]["ids"] = [fr["ids"][k] for k in ks]; d2["fr"]["depth"] = [fr["depth"][k] for k in ks]; d2["t"] = d["t"][ks]
    return s2c.driftcurve(d2, P[ks], step=1, seed=seed)

def show(name, c):
    s = s2c.drift_score(c); print(f"{name:28s} short {s['short_cm']} long {s['long_cm']} | " + " ".join(f"{x['gap_s']}:{x['med_cm']}({x['pairs']})" for x in c), flush=True); return s
