import sys, pickle, json, numpy as np
from fraglib import *
d = s2c.load(s2c.LAB); t = d["t"]; P = d["P_fix"]
pf = json.load(open(d["bd"] + "/pose_fix.json", encoding="utf-8")); s = pf["steps"][0]
print({k: (np.shape(v) if isinstance(v, list) else v) for k, v in s.items() if k in ("t", "dz", "tilt", "dz_estimate", "dz_range_cm", "dz_max_abs_cm", "dz_p5_p95_cm", "frames_supported_pct", "resid_med_cm", "levels")})
dz = np.array(s["dz_estimate"] if s.get("dz_estimate") is not None else s["dz"], float); ts = np.array(s["t"]); print(dz.shape, ts.shape)
raw = pickle.load(open("dev8/clouds.pkl", "rb")); E = pickle.load(open("dev8/edges_geo.pkl", "rb")); segs = E["segs"]
print("frag  t_mid  camz  floor_z(n pts)   engine_dz_cm")
for f, ((X, C, N), sg) in enumerate(zip(raw, segs)):
    m = N[:, 2] > 0.9; z = X[m, 2]; camz = P[sg, 2, 3].mean()
    if m.sum() > 300:
        h, e = np.histogram(z, bins=np.arange(-3, 2, 0.02)); k = np.argmax(h); fz = (e[k] + e[k + 1]) / 2; nf = h[max(0, k - 1):k + 2].sum()
        # lowest plane with >= 300 pts
        ok = np.nonzero(h >= 150)[0]; lowz = (e[ok[0]] + e[ok[0] + 1]) / 2 if len(ok) else np.nan
    else: fz, nf, lowz = np.nan, 0, np.nan
    ez = np.interp(t[sg].mean(), ts, dz) if dz.ndim == 1 and len(dz) == len(ts) else np.nan
    print(f"{f:3d} {t[sg].mean()-t[0]:6.0f} {camz:6.2f}  mode {fz:6.2f} ({nf:5d}) lowest {lowz:6.2f}   {100*ez:6.1f}")
