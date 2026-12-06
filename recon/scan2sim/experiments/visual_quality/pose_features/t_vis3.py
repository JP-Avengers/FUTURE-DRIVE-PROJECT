import sys, numpy as np, cv2
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); P0 = d["P_fix"]; P1 = np.load(sys.argv[1]); t = d["t"]; w, h, fx, fy, cx, cy = d["K"]
kref = 1446; z = s2c.depth(d, kref); m = (z > 0.3) & (z < 3.0); vv_, uu_ = np.nonzero(m); zz = z[m]; X = np.stack([(uu_-cx)/fx*zz, (vv_-cy)/fy*zz, zz], 1) @ P0[kref][:3,:3].T + P0[kref][:3,3]; c = np.median(X, 0)
rel = c[None] - P0[:, :3, 3]; dist = np.linalg.norm(rel, axis=1); cosang = np.einsum("ni,ni->n", rel, P0[:, :3, 2]) / np.maximum(dist, 1e-6)
ks = np.nonzero((dist < 2.5) & (dist > 0.4) & (cosang > np.cos(np.radians(25))))[0]; print("frames:", ks)
u, v = np.meshgrid(np.arange(w), np.arange(h)); u, v = u.ravel(), v.ravel()
def diffimg(P, a, b):
    Da, Db = s2c.depth(d, a), s2c.depth(d, b); z = Da[v, u]; m = (z > 0.3) & (z < 3.5)
    X = np.stack([(u[m]-cx)/fx*z[m], (v[m]-cy)/fy*z[m], z[m]], 1) @ P[a][:3,:3].T + P[a][:3,3]; Xc = (X - P[b][:3,3]) @ P[b][:3,:3]; zz = Xc[:,2]; ok = zz > 0.3
    uu, vv = np.round(Xc[ok,0]/zz[ok]*fx+cx).astype(int), np.round(Xc[ok,1]/zz[ok]*fy+cy).astype(int); inb = (uu>=0)&(uu<w)&(vv>=0)&(vv<h)
    img = np.zeros((h, w, 3), np.uint8); dd = Db[vv[inb], uu[inb]]; e = zz[ok][inb] - dd; val = (dd > 0.3) & (np.abs(e) < 0.4)
    col = np.zeros((val.sum(), 3)); ee = np.clip(e[val] / 0.15, -1, 1); col[:, 2] = 255 * np.clip(ee, 0, 1); col[:, 0] = 255 * np.clip(-ee, 0, 1); col[:, 1] = 255 * (1 - np.abs(ee)); img[vv[inb][val], uu[inb][val]] = col
    return img, 100*np.median(np.abs(e[val])) if val.sum() else -1
rows = []
for a, b in ((ks[2], ks[-3]), (ks[len(ks)//2], ks[-2]), (ks[1], ks[len(ks)//2+2]), (ks[5], ks[-6])):
    i0, e0 = diffimg(P0, a, b); i1, e1 = diffimg(P1, a, b)
    r = cv2.resize(np.hstack([s2c.color_small(d, a)[:, :, ::-1], s2c.color_small(d, b)[:, :, ::-1], i0, i1]), None, fx=1.5, fy=1.5, interpolation=cv2.INTER_NEAREST)
    cv2.putText(r, f"a={a} t={t[a]-t[0]:.0f}s | b={b} t={t[b]-t[0]:.0f}s | diff before {e0:.1f}cm | diff after {e1:.1f}cm (green 0, red/blue +-15cm)", (5, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0,255,255), 1); rows.append(r)
cv2.imwrite("dbg_region1446.jpg", np.vstack(rows))
