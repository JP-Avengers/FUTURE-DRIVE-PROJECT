import os
import sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
d = s2c.load(s2c.LAB); P=d["P_fix"]; R0=d["P_raw"]
dt=np.linalg.norm(P[:,:3,3]-R0[:,:3,3],axis=1)
def ang(a,b):
    M=np.einsum('nji,njk->nik',a,b); return np.degrees(np.arccos(np.clip((np.trace(M,axis1=1,axis2=2)-1)/2,-1,1)))
da=ang(P[:,:3,:3],R0[:,:3,:3])
for k in (0,40,79,250,503,1000,1999): print(k, "dtrans m %.3f drot deg %.2f"%(dt[k],da[k]))
print("first504 dtrans max %.3f median %.3f ; drot max %.2f median %.2f"%(dt[:504].max(),np.median(dt[:504]),da[:504].max(),np.median(da[:504])))
print("all dtrans max %.3f ; drot max %.2f"%(dt.max(),da.max()))
