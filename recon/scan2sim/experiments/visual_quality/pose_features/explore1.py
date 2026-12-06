import os
import sys, time, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
for job in (s2c.LAB, s2c.CORRIDOR):
    t0=time.time(); d = s2c.load(job); print(job, "load", round(time.time()-t0,1))
    t = d["t"]; N=len(t); print("N", N, "t", t[0], t[-1], "dt med", np.median(np.diff(t)), "max", np.diff(t).max())
    print("K", d["K"], "Kfull0", d["Kfull"][0], "row[:5]", d["row"][:5], "odo rows", len(d["odometry"]))
    Pr, Pf = d["P_raw"], d["P_fix"]
    dT = np.linalg.norm(Pr[:,:3,3]-Pf[:,:3,3],axis=1); print("raw-fix transl diff: med %.3f max %.3f"%(np.median(dT), dT.max()))
    R = np.einsum("nij,nkj->nik", Pr[:,:3,:3], Pf[:,:3,:3]); ang = np.degrees(np.arccos(np.clip((np.trace(R,axis1=1,axis2=2)-1)/2,-1,1))); print("rot diff deg med %.2f max %.2f"%(np.median(ang), ang.max()))
    # 60Hz odometry steps
    od = d["odometry"]; st = np.linalg.norm(np.diff(od[:,2:5],axis=0),axis=1); dt = np.diff(od[:,0])
    print("60Hz step: med %.4f p99 %.4f max %.4f; dt med %.4f max %.3f"%(np.median(st), np.percentile(st,99), st.max(), np.median(dt), dt.max()))
    big = np.nonzero(st > 0.03)[0]; print("steps>3cm:", len(big), big[:40], np.round(st[big[:40]],3))
    # keyframe steps raw vs fix
    sr = np.linalg.norm(np.diff(Pr[:,:3,3],axis=0),axis=1); sf = np.linalg.norm(np.diff(Pf[:,:3,3],axis=0),axis=1)
    print("kf step raw med %.3f max %.3f | fix med %.3f max %.3f"%(np.median(sr), sr.max(), np.median(sf), sf.max()))
    print("odo pos vs P_raw (first 3):", od[d["row"][:3],2:5], Pr[:3,:3,3])
    cap = cv2.VideoCapture(d["video"]); print("video frames", cap.get(cv2.CAP_PROP_FRAME_COUNT), cap.get(cv2.CAP_PROP_FPS), cap.get(cv2.CAP_PROP_FRAME_WIDTH), cap.get(cv2.CAP_PROP_FRAME_HEIGHT), int(cap.get(cv2.CAP_PROP_FOURCC)).to_bytes(4,'little'))
    t0=time.time(); n=0
    for i in range(300): cap.grab(); n+=1
    print("grab fps", n/(time.time()-t0)); t0=time.time()
    for i in range(60): cap.read()
    print("read fps", 60/(time.time()-t0)); cap.release()
