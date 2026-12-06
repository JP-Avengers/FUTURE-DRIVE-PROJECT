import os
import sys, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]
for p in ["e_out2/mesh_raw.ply", "t_out2/mesh_w3.ply"]:
    print(p, s2c.violation_rate(d, p, P), s2c.components(p))
