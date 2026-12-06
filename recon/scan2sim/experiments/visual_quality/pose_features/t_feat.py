import sys, time, numpy as np, cv2, os
import pfeat as pf, s2c
job = s2c.LAB if sys.argv[1]=="lab" else s2c.CORRIDOR
d = s2c.load(job); A = pf.anchors(d, d["P_fix"]); print("anchors", len(A), "of", len(d["t"]))
if len(sys.argv) > 2: A = A[:int(sys.argv[2])]
t0=time.time(); F = pf.extract(d, A); print("extract", time.time()-t0)
os.makedirs("cache", exist_ok=True); pf.save_feats(f"cache/feat_{sys.argv[1]}{'_sub' if len(sys.argv)>2 else ''}.npz", A, F)
print(np.percentile([len(f["xy"]) for f in F],[0,5,25,50,75,100]))
