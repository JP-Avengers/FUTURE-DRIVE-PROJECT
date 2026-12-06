import sys, time, numpy as np, cv2, os, pickle, json
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]; N = len(P); step = 8
ks = np.arange(0, N, step); t = d["t"][ks]; dn = pf.Dense(d, ks)
w, h, fx, fy, cx, cy = d["K"]; u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8)); u, v = u.ravel(), v.ravel(); D = [s2c.depth(d, k) for k in ks]
def pair(Pa, Pb, a, b):
    z = D[a][v, u]; m = (z > 0.3) & (z < 3.5); z = z[m]
    if len(z) < 100: return None
    X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ Pa[:3, :3].T + Pa[:3, 3]
    Xc = (X - Pb[:3, 3]) @ Pb[:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
    uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
    inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
    if inb.sum() < 120: return None
    dd = D[b][vv[inb], uu[inb]]; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); near = e < 0.4
    if near.sum() < 80 or near.mean() < 0.5: return None
    return float(np.median(e[near]))
rng = np.random.default_rng(0); res = []
for lo, hi in s2c.BINS:
    I, J = np.nonzero((t[None, :] - t[:, None] > lo) & (t[None, :] - t[:, None] <= hi)); sel = rng.permutation(len(I))[:3000]; r = 0
    for a, b in zip(I[sel], J[sel]):
        e = pair(P[ks[a]], P[ks[b]], a, b)
        if e is not None:
            r += 1; rec = dict(bin=f"{lo}-{hi}", a=int(a), b=int(b), e0=e)
            if lo >= 60:
                T0 = pf.inv(P[ks[b]]) @ P[ks[a]]                     # a -> b   (source a, target b)
                rv = pf.refine_verify(dn, b, a, T0, iters=10)
                if rv is not None:
                    T1 = rv["T"]; dT = pf.inv(T0) @ T1; rec.update(e1=pair(np.eye(4), pf.inv(T1), a, b) , dt=float(np.linalg.norm(dT[:3,3])), dr=float(pf.rot_deg(dT[:3,:3])), **{k: rv["st"][k] for k in ("n_agree","agree_frac","med_dz_cm")})
                    ev = np.sort(np.linalg.eigvalsh(rv["info"])); rec["cond"] = float(ev[0]/ev[-1])
            res.append(rec)
        if r >= 500: break
pickle.dump(dict(ks=ks, res=res), open("cache/diag_lab.pkl","wb"))
for b in ("60-120","120-240","240-480","480-900"):
    R = [r for r in res if r["bin"]==b]; R1 = [r for r in R if r.get("e1") is not None]
    print(b, "pairs", len(R), "med e0 %.2f"%(100*np.median([r["e0"] for r in R])), "| refined", len(R1), "e0 %.2f -> e1 %.2f"%(100*np.median([r["e0"] for r in R1]), 100*np.median([r["e1"] for r in R1])),
          "ICP shift cm pct", np.percentile([100*r["dt"] for r in R1],[25,50,75,90]).round(1), "rot deg", np.percentile([r["dr"] for r in R1],[50,90]).round(2), "agree_frac med %.2f"%np.median([r["agree_frac"] for r in R1]))
# which frames carry the worst error?
bad = [r for r in res if r["bin"] in ("120-240","240-480") and r["e0"]>0.06]; print("bad pairs (kf a, kf b, e0 cm, e1 cm, shift cm, rot):")
for r in bad[:40]: print(ks[r["a"]], ks[r["b"]], round(100*r["e0"],1), None if r.get("e1") is None else round(100*r["e1"],1), None if "dt" not in r else round(100*r["dt"],1), None if "dr" not in r else round(r["dr"],2), r.get("agree_frac"))
