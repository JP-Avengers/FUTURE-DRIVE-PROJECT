import os
import sys, json, numpy as np, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
S="<SCRATCH>/vt2/floaters/"
d = s2c.load(s2c.LAB); P = d["P_fix"]; base = s2c.LAB + "/build/mesh_raw.ply"
ks=[0,815,1183,1919]
s2c.compare(d, [("before", base, P), ("after", S+"out_lab/clean.ply", P), ("removed only", S+"out_lab/removed.ply", P), ("engine rule kept", S+"out_eng_lab/kept.ply", P)], ks, "ba_lab.png", size=(480,360))
