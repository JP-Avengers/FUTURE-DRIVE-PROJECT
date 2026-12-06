import os
import sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c, cv2
S="<SCRATCH>/vt2/floaters/"
d = s2c.load(s2c.LAB); P = d["P_fix"]; base = s2c.LAB + "/build/mesh_raw.ply"
sb=s2c.scene_from_ply(base); sa=s2c.scene_from_ply(S+"out_lab/clean.ply"); se=s2c.scene_from_ply(S+"out_eng_lab/kept.ply")
for k in [0,79,447,815,1032,1183,1278,1446,1650,1776,1919]:
    ib=sb.view(P[k],d["K"],(800,600))[0].astype(int); ia=sa.view(P[k],d["K"],(800,600))[0].astype(int); ie=se.view(P[k],d["K"],(800,600))[0].astype(int)
    print(k, "clean diff %", round(100*(np.abs(ib-ia).sum(2)>30).mean(),2), "engine diff %", round(100*(np.abs(ib-ie).sum(2)>30).mean(),2))
s2c.compare(d, [("before", base, P), ("after", S+"out_lab/clean.ply", P), ("engine kept", S+"out_eng_lab/kept.ply", P)], [79,1776,1446], "ba2.png", size=(600,450))
