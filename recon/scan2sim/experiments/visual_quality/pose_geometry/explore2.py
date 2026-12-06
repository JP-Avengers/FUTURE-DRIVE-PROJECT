import os
import sys, json, numpy as np, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
from scipy.spatial.transform import Rotation as R
from scipy.ndimage import median_filter
for job in (s2c.LAB, s2c.CORRIDOR):
    d = s2c.load(job); od = d["odometry"]; t = od[:,0]; p = od[:,2:5]; q = R.from_quat(od[:,5:9])
    dt = np.diff(t); st = np.linalg.norm(np.diff(p,axis=0),axis=1); rot = (q[:-1].inv()*q[1:]).magnitude()*180/np.pi
    v = st/np.maximum(dt,1e-4); w = rot/np.maximum(dt,1e-4)
    vm = median_filter(v, 15); wm = median_filter(w, 15)
    ex = st - vm*dt; exr = rot - wm*dt
    print(job[-12:], "dt max", dt.max(), "n dt>0.05", (dt>0.05).sum())
    for th in (0.005, 0.01, 0.02, 0.05): print("  excess step >", th, (ex>th).sum(), " rot excess > deg", th*100, (exr>th*100).sum())
    idx = np.argsort(-ex)[:25]; idx.sort()
    print("  top excess:", [(round(float(t[i]-t[0]),1), round(float(100*ex[i]),1), round(float(exr[i]),2)) for i in idx])
    # pose_fix flags frames
    pf = json.load(open(d["bd"]+"/pose_fix.json", encoding="utf-8"))
    for s in pf["steps"]:
        print("  step", s["kind"], s.get("status"), [k for k in s.keys()])
        for k in ("jump_frames","tilt_big_frames"):
            if k in s: print("   ", k, len(s[k]), s[k][:40])
        for kk,vv in s.items():
            if isinstance(vv, dict) and kk!="params": print("   ", kk, {a:(b if not isinstance(b,(list,dict)) else (type(b).__name__,len(b))) for a,b in vv.items()})
    print("drift raw", s2c.drift_score(s2c.driftcurve(d, d["P_raw"])), [c["med_cm"] for c in s2c.driftcurve(d, d["P_raw"])])
    print("drift fix", [c["med_cm"] for c in s2c.driftcurve(d, d["P_fix"])], [c["pairs"] for c in s2c.driftcurve(d, d["P_fix"])])
