import os
import sys, json, numpy as np, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
for job in (s2c.LAB, s2c.CORRIDOR):
    d = s2c.load(job); t = d["t"]; P = d["P_raw"]; Pf = d["P_fix"]
    print(job, len(t), "dur", t[-1]-t[0], "K", d["K"])
    dt = np.diff(t); print("dt med/max", np.median(dt), dt.max(), "n>0.6", (dt>0.6).sum())
    st = np.linalg.norm(np.diff(P[:, :3, 3], axis=0), axis=1); sp = st/np.maximum(dt,1e-3)
    print("step med", np.median(st), "max", st.max(), "speed med/p99/max", np.median(sp), np.percentile(sp,99), sp.max())
    dd = np.linalg.norm(P[:, :3, 3]-Pf[:, :3, 3], axis=1); print("raw-fix diff med/max", np.median(dd), dd.max())
    pf = json.load(open(d["bd"]+"/pose_fix.json", encoding="utf-8")); print({k:(v if not isinstance(v,(list,dict)) else (type(v).__name__, len(v))) for k,v in pf.items()})
    od = d["odometry"]; print("odo rows", od.shape, "hz", 1/np.median(np.diff(od[:,0])))
    # odo-level jumps
    v = np.linalg.norm(np.diff(od[:,2:5],axis=0),axis=1)/np.maximum(np.diff(od[:,0]),1e-4)
    a = np.abs(np.diff(v)); print("odo speed med/p99/max", np.median(v), np.percentile(v,99), v.max(), "n speed>3", (v>3).sum())
