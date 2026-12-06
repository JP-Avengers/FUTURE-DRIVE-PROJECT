import sys, time, numpy as np, cv2, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
for job in (s2c.LAB, s2c.CORRIDOR):
    d = s2c.load(job); kf = d["Kfull"]; print(d["K"], "scaled fx const:", d["K"][2]*1920/256)
    print("fx pct", np.percentile(kf[:,0],[0,1,5,25,50,75,95,99,100]).round(1)); print("cx", np.percentile(kf[:,2],[0,50,100]).round(1), "cy", np.percentile(kf[:,3],[0,50,100]).round(1))
    print("fx over time (every 100 kf):", kf[::100,0].round(0))
    print(open(d["src"]+"/camera_matrix.csv").read())
    import os; print(os.listdir(d["src"]))
