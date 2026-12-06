import sys, numpy as np, cv2, pickle
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); P0 = d["P_fix"]; P1 = np.load(sys.argv[1]); N = len(P0); step = 8
ks = np.arange(0, N, step); t = d["t"][ks]; w, h, fx, fy, cx, cy = d["K"]; u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8)); u, v = u.ravel(), v.ravel(); D = [s2c.depth(d, k) for k in ks]
def pair(P, a, b, full=False):
    z = D[a][v, u]; m = (z > 0.3) & (z < 3.5); z = z[m]
    if len(z) < 100: return None
    X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ P[ks[a]][:3, :3].T + P[ks[a]][:3, 3]
    Xc = (X - P[ks[b]][:3, 3]) @ P[ks[b]][:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
    uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
    inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
    if inb.sum() < 120: return None
    dd = D[b][vv[inb], uu[inb]]; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); near = e < 0.4
    if near.sum() < 80 or near.mean() < 0.5: return None
    return (float(np.median(e[near])), int(near.sum()), float(np.median(zz[inb][val][near]))) if full else float(np.median(e[near]))
rng = np.random.default_rng(0); out = []
for lo, hi in s2c.BINS:
    I, J = np.nonzero((t[None, :] - t[:, None] > lo) & (t[None, :] - t[:, None] <= hi)); sel = rng.permutation(len(I))[:3000]; r = 0
    for a, b in zip(I[sel], J[sel]):
        e = pair(P0, a, b, True)
        if e is not None:
            r += 1; e1 = pair(P1, a, b, True); out.append((lo, ks[a], ks[b], e[0], e[1], e[2], None if e1 is None else e1[0]))
        if r >= 500: break
for lo in (120, 240, 480):
    R = [o for o in out if o[0] == lo]; e0 = np.array([o[3] for o in R]); e1 = np.array([np.nan if o[6] is None else o[6] for o in R]); n = np.array([o[4] for o in R]); zz = np.array([o[5] for o in R])
    print(f"bin {lo}: {len(R)} baseline pairs; med e0 {100*np.median(e0):.2f}; same pairs after: med {100*np.nanmedian(e1):.2f} (lost {int(np.isnan(e1).sum())}); improved {(e1<e0).sum()} worse {(e1>e0).sum()}")
    print("   e_after by #near points: <150: %.2f (n=%d) | 150-300: %.2f (n=%d) | >300: %.2f (n=%d)"%(100*np.nanmedian(e1[n<150]), (n<150).sum(), 100*np.nanmedian(e1[(n>=150)&(n<300)]), ((n>=150)&(n<300)).sum(), 100*np.nanmedian(e1[n>=300]), (n>=300).sum()))
    print("   e_after by median range: <1.5m: %.2f (n=%d) | 1.5-2.5: %.2f (n=%d) | >2.5: %.2f (n=%d)"%(100*np.nanmedian(e1[zz<1.5]), (zz<1.5).sum(), 100*np.nanmedian(e1[(zz>=1.5)&(zz<2.5)]), ((zz>=1.5)&(zz<2.5)).sum(), 100*np.nanmedian(e1[zz>=2.5]), (zz>=2.5).sum()))
R = sorted([o for o in out if o[0] in (120, 240) and o[6] is not None], key=lambda o: -o[6])
print("worst after (a, b, e0, e1, npts, range):"); [print("  ", o[1], o[2], round(100*o[3],1), round(100*o[6],1), o[4], round(o[5],2)) for o in R[:30]]
cnt = {}
for o in R[:40]:
    for k in (o[1], o[2]): cnt[k//40*40] = cnt.get(k//40*40, 0) + 1
print("keyframe blocks (40) in worst 40:", sorted(cnt.items(), key=lambda x: -x[1])[:12])
