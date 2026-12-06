import os
import sys, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c, fuse
d = s2c.load(s2c.LAB); P = d["P_fix"]; ks = list(range(0, 1999, 8))
for tm in (2.0, 3.0, 4.0, 6.0):
    r = fuse.fuse(d, P, f"exp_tm{tm}", [0], ks, trunc_mult=tm); p = r["meshes"]["0"]["ply"]
    print("trunc_mult", tm, s2c.violation_rate(d, p, P), s2c.components(p)["small_pieces"], r["total_s"], flush=True)
