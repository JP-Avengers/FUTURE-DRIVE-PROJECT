import sys, time, numpy as np, cv2, os
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); ks = [0, 79, 600, 1032, 1446, 1776]
fr = s2c.read_frames(d["video"], d["row"][ks]); tiles=[]
for k in ks:
    g = cv2.cvtColor(cv2.resize(fr[int(d["row"][k])], (960,720), interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2GRAY)
    for ct in (0.04, 0.03, 0.02):
        t0=time.time(); kp, des = cv2.SIFT_create(nfeatures=0, contrastThreshold=ct).detectAndCompute(g, None); dt=time.time()-t0
        xy = np.array([p.pt for p in kp], np.float32); D = s2c.depth(d,k); z, X = pf.depth_at(D, d["K"], xy)
        w,h = 256,192; s=w/960; ui=np.clip(np.round((xy[:,0]+.5)*s-.5).astype(int),0,w-1); vi=np.clip(np.round((xy[:,1]+.5)*s-.5).astype(int),0,h-1)
        print(k, "ct", ct, "kp", len(kp), "center depth valid", (D[vi,ui]>0.3).sum(), "pass", (z>0).sum(), "depth valid frac", (D>0).mean().round(2), "t %.2f"%dt)
    img = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
    for p,zz in zip(xy, z): cv2.circle(img, (int(p[0]),int(p[1])), 3, (0,255,0) if zz>0 else (0,0,255), 1)
    Dv = cv2.resize((np.clip(D/4,0,1)*255).astype(np.uint8),(960,720),interpolation=cv2.INTER_NEAREST); tiles.append(np.hstack([img, cv2.applyColorMap(Dv, cv2.COLORMAP_JET)]))
cv2.imwrite("dbg_feat.jpg", cv2.resize(np.vstack(tiles), None, fx=0.5, fy=0.5))
