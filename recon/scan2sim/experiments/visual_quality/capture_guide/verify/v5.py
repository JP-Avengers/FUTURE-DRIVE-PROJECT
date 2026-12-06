import os
import sys, json, numpy as np
for a,b in (("v_m2.json","../m2_lab.json"),("v_m3.json","../m3_lab.json"),("v_m4.json","../m4_lab.json")):
    print(a, "IDENTICAL" if json.load(open(a))==json.load(open(b)) else "DIFF")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
F3 = "<SCRATCH>/vt/one_first3/build/mesh_raw.ply"
d = s2c.load(s2c.LAB); P=d["P_fix"]; P0=d["P_raw"]
def subset(n):
    s=dict(d); fr=dict(d["fr"])
    for k in ("times","poses","ids","color","depth"): fr[k]=fr[k][:n]
    s["fr"]=fr; s["t"]=d["t"][:n]; return s
for seed in (0,1):
    print("whole P_fix seed",seed, s2c.violation_rate(d,d["mesh"],P,seed=seed), flush=True)
    print("first3 vs 504 kf P_raw seed",seed, s2c.violation_rate(subset(504),F3,P0[:504],seed=seed), flush=True)
print("whole vs first 504 kf only", s2c.violation_rate(subset(504),d["mesh"],P[:504]), flush=True)
print("first3 vs ALL 1999 kf", s2c.violation_rate(d,F3,P), flush=True)
