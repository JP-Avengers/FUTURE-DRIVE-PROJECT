import os
"""M2: (a) drift curve inside sub-windows of the LAB capture (is it the capture length that matters?)  (b) same-surface acceptance rate by gap bin  (c) short-gap error by distance"""
import sys, json, copy, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]; t = d["t"] - d["t"][0]
def sub(lo, hi):
    m = np.nonzero((t >= lo) & (t < hi))[0]; s = dict(d); fr = dict(d["fr"])
    for k in ("times", "poses", "ids", "color", "depth"): fr[k] = [fr[k][i] for i in m] if not isinstance(fr[k], np.ndarray) else fr[k][m]
    s["fr"] = fr; s["t"] = d["t"][m]; return s, P[m]
res = {}
print("window curves (step=2)")
for lo, hi in [(0, 60), (0, 120), (0, 180), (0, 300), (180, 360), (360, 540), (540, 715)]:
    s, Ps = sub(lo, hi); c = s2c.driftcurve(s, Ps, step=2, max_pairs=500)
    res[f"{lo}-{hi}"] = c; print(lo, hi, len(Ps), [(x["gap_s"], x["pairs"], x["med_cm"]) for x in c if x["med_cm"] is not None])
# (b) acceptance by gap bin + (c) error vs distance for short gap
w, h, fx, fy, cx, cy = d["K"]; ks = np.arange(0, len(t), 8); tk = d["t"][ks]
u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8)); u, v = u.ravel(), v.ravel(); D = [s2c.depth(d, k) for k in ks]
def pair(a, b, keep=False):
    z = D[a][v, u]; m = (z > 0.3) & (z < 3.5); z0 = z[m]
    if len(z0) < 100: return "few", None
    X = np.stack([(u[m] - cx) / fx * z0, (v[m] - cy) / fy * z0, z0], 1) @ P[ks[a]][:3, :3].T + P[ks[a]][:3, 3]
    Xc = (X - P[ks[b]][:3, 3]) @ P[ks[b]][:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
    uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]; zs = z0[ok]
    inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
    if inb.sum() < 120: return "nooverlap", None
    dd = D[b][vv[inb], uu[inb]]; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); near = e < 0.4
    if near.sum() < 80 or near.mean() < 0.5: return "notsame", None
    return "ok", (e[near], zs[inb][val][near])
rng = np.random.default_rng(0); acc = []
for lo, hi in s2c.BINS:
    I, J = np.nonzero((tk[None, :] - tk[:, None] > lo) & (tk[None, :] - tk[:, None] <= hi))
    if not len(I): continue
    sel = rng.permutation(len(I))[:3000]; cnt = dict(ok=0, few=0, nooverlap=0, notsame=0); n = 0; E = []; Z = []
    for a, b in zip(I[sel], J[sel]):
        st, r = pair(a, b); cnt[st] += 1; n += 1
        if st == "ok":
            E.append(r[0]); Z.append(r[1])
            if cnt["ok"] >= 500: break
    acc.append(dict(gap=f"{lo}-{hi}", tried=n, **cnt, accept_pct=round(100 * cnt["ok"] / n, 1)))
    if hi <= 10 and E: res.setdefault("short_E", []).append((np.concatenate(E), np.concatenate(Z)))
print("acceptance"); [print(a) for a in acc]; res["acceptance"] = acc
SE = res.pop("short_E"); E = np.concatenate([x[0] for x in SE]); Z = np.concatenate([x[1] for x in SE]); dist = []
for lo, hi in [(0.3, 1), (1, 1.5), (1.5, 2), (2, 2.5), (2.5, 3.5)]:
    m = (Z >= lo) & (Z < hi); dist.append(dict(range_m=f"{lo}-{hi}", points=int(m.sum()), med_cm=round(100 * float(np.median(E[m])), 2), p90_cm=round(100 * float(np.percentile(E[m], 90)), 2)))
print("short-gap (<10 s) error by distance"); [print(x) for x in dist]; res["by_distance"] = dist
json.dump(res, open("m2_lab.json", "w"), indent=1)
