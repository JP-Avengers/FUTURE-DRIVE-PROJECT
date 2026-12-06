import sys, numpy as np, cv2
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); N = len(d["t"]); t = d["t"]; w, h, fx, fy, cx, cy = d["K"]; ks = np.arange(0, N, 8)
u, v = np.meshgrid(np.arange(2, w, 4), np.arange(2, h, 4)); u, v = u.ravel(), v.ravel(); D = {k: s2c.depth(d, k) for k in ks}
bins = [(0.3, 1), (1, 2), (2, 3), (3, 4), (4, 5)]
for nm, P in (("P_fix", d["P_fix"]), ("new", np.load(sys.argv[1]))):
    rng = np.random.default_rng(0); acc = {b: [] for b in bins}
    I, J = np.nonzero(np.abs(t[ks][None] - t[ks][:, None]) > 60); sel = rng.permutation(len(I))[:6000]
    for a, b in zip(ks[I[sel]], ks[J[sel]]):
        z = D[a][v, u]; m = (z > 0.3) & (z < 1.8); z = z[m]                      # a sees it from near (reliable)
        if len(z) < 200: continue
        X = np.stack([(u[m]-cx)/fx*z, (v[m]-cy)/fy*z, z], 1) @ P[a][:3,:3].T + P[a][:3,3]; Xc = (X - P[b][:3,3]) @ P[b][:3,:3]; zz = Xc[:,2]; ok = zz > 0.3
        uu, vv = np.round(Xc[ok,0]/zz[ok]*fx+cx).astype(int), np.round(Xc[ok,1]/zz[ok]*fy+cy).astype(int); zz = zz[ok]; inb = (uu>=2)&(uu<w-2)&(vv>=2)&(vv<h-2)
        if inb.sum() < 100: continue
        dd = D[b][vv[inb], uu[inb]]; e = zz[inb] - dd; val = (dd > 0.3) & (np.abs(e) < 0.4)
        if val.sum() < 60 or val.mean() < 0.5: continue
        for lo, hi in bins:
            mm = val & (dd >= lo) & (dd < hi)
            if mm.sum() >= 30: acc[(lo, hi)].append((np.median(e[mm]), np.median(np.abs(e[mm]))))
    print(nm, "| range of the surface in the OTHER frame -> pairs, median signed diff (cm; + = other frame measured it nearer), median |diff| (cm)")
    for b in bins:
        r = np.array(acc[b]); print(f"   {b[0]}-{b[1]} m: n={len(r)}" + (f"  signed {100*np.median(r[:,0]):+.2f}  abs {100*np.median(r[:,1]):.2f}" if len(r) >= 10 else ""))
