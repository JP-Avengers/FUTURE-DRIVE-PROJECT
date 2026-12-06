import sys, numpy as np, cv2
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); P = np.load("cache/P_lab_dense.npy"); w, h, fx, fy, cx, cy = d["K"]
u, v = np.meshgrid(np.arange(w), np.arange(h)); u, v = u.ravel(), v.ravel(); rows = []
for a, b in ((744,1984), (1016,1952), (680,1072), (720,1048), (824,1448), (1112,1600)):
    Da, Db = s2c.depth(d, a), s2c.depth(d, b); z = Da[v, u]; m = (z > 0.3) & (z < 3.5)
    X = np.stack([(u[m]-cx)/fx*z[m], (v[m]-cy)/fy*z[m], z[m]], 1) @ P[a][:3,:3].T + P[a][:3,3]; Xc = (X - P[b][:3,3]) @ P[b][:3,:3]; zz = Xc[:,2]; ok = zz > 0.3
    uu, vv = np.round(Xc[ok,0]/zz[ok]*fx+cx).astype(int), np.round(Xc[ok,1]/zz[ok]*fy+cy).astype(int); inb = (uu>=0)&(uu<w)&(vv>=0)&(vv<h)
    img = np.zeros((h, w, 3), np.uint8); dd = Db[vv[inb], uu[inb]]; e = zz[ok][inb] - dd; val = (dd > 0.3) & (np.abs(e) < 0.4)
    col = np.zeros((val.sum(), 3)); ee = np.clip(e[val] / 0.15, -1, 1); col[:, 2] = 255 * np.clip(ee, 0, 1); col[:, 0] = 255 * np.clip(-ee, 0, 1); col[:, 1] = 255 * (1 - np.abs(ee))
    img[vv[inb][val], uu[inb][val]] = col
    # where in image a the compared points are
    ia = s2c.color_small(d, a)[:, :, ::-1].copy(); ib = s2c.color_small(d, b)[:, :, ::-1].copy()
    src = np.zeros((h, w), bool); idx = np.nonzero(m)[0][ok][inb][val]; src[v[idx], u[idx]] = True; ia[~src] = ia[~src] // 3
    r = cv2.resize(np.hstack([ia, ib, img]), None, fx=1.5, fy=1.5, interpolation=cv2.INTER_NEAREST)
    cv2.putText(r, f"a={a} (compared pts bright) | b={b} | depth diff in b: green=0, red=+15cm (a behind b), blue=-15cm; med|e| {100*np.median(np.abs(e[val])):.1f}cm", (5, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0,255,255), 1); rows.append(r)
cv2.imwrite("dbg_pairs2.jpg", np.vstack(rows))
