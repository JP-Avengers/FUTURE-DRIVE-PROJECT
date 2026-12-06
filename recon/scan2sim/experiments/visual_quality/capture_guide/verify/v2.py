import os
import sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
from scan2sim import stray_mesh
d = s2c.load(s2c.LAB); P=d["P_fix"]
m = r"<SCRATCH>/vt/one_first3/map"
f = stray_mesh.read_map(m); print(len(f["times"]))
n=len(f["times"]); t=d["t"]
print("time match", np.abs(f["times"]-t[:n]).max(), "t[503]-t0", t[503]-t[0])
print("raw pose diff vs P_raw", np.abs(f["poses"]-d["P_raw"][:n]).max(), "vs P_fix", np.abs(f["poses"]-P[:n]).max())
print(np.abs(d["P_raw"]-P).max(axis=(1,2))[:n].max())
import json; print(open(m+"/pose_fix.json").read()[:300])
# sanity of P_fix
R=P[:,:3,:3]; print("orth err", np.abs(np.einsum('nij,nkj->nik',R,R)-np.eye(3)).max(), "det", np.linalg.det(R).min(), np.linalg.det(R).max())
z=P[:,2,3]; print("height range", z.min(), z.max(), np.percentile(z,[5,50,95]))
st=np.linalg.norm(np.diff(P[:,:3,3],axis=0),axis=1); print("step max",st.max(), np.percentile(st,99), "big steps",(st>0.3).sum())
