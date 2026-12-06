import sys, time, numpy as np, cv2, os, pickle
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); A, F = pf.load_feats("cache/feat_lab.npz"); P = d["P_fix"]; dn = pf.Dense(d, A)
pairs, ov = pf.candidates(d, A, P, dn, log=lambda s: None)
t = d["t"][A]; n=len(A); fwd = P[A][:, :3, 2]; ang = np.degrees(np.arccos(np.clip(fwd @ fwd.T, -1, 1))); gap = t[None,:]-t[:,None]
print("valid coarse frac", (dn.X[:, 4::10, 4::10][...,2]>0.3).mean())
for g in (3, 20):
    m = gap > g
    for o in (0.1, 0.25, 0.5):
        print("gap>%d ov>=%.2f:"%(g,o), int((m & (ov>=o)).sum()), " ang<=50:", int((m & (ov>=o) & (ang<=50)).sum()), " ang<=30:", int((m & (ov>=o) & (ang<=30)).sum()))
# per-anchor: number of distinct later passes
m = (gap>20)&(ov>=0.25)&(ang<=50); print("anchors with any later overlap:", (m.any(1)|m.any(0)).sum(), "/", n)
# driftcurve-like: how many of the metric's pairs (kf step 8) with gap>120 exist? positions
pos = P[A][:,:3,3]; D = np.linalg.norm(pos[:,None]-pos[None],axis=-1); print("pairs gap>20 within 0.5 m:", int(((gap>20)&(D<0.5)).sum()), "within 0.5m & ang<=50:", int(((gap>20)&(D<0.5)&(ang<=50)).sum()))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
fig, ax = plt.subplots(1,2, figsize=(14,6)); sc = ax[0].scatter(pos[:,0], pos[:,1], c=t-t[0], s=4, cmap="turbo"); plt.colorbar(sc, ax=ax[0]); ax[0].set_aspect("equal"); ax[0].set_title("anchor xy, colour = time s")
ax[0].quiver(pos[::3,0], pos[::3,1], fwd[::3,0], fwd[::3,1], scale=40, width=0.002)
ax[1].imshow((m|m.T), cmap="gray"); ax[1].set_title("overlap matrix (anchors)"); plt.savefig("dbg_traj.png", dpi=80)
