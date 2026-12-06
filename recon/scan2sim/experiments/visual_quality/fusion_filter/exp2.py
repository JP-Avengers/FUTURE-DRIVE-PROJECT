import os
import sys, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c, fuse, cmp_impl
d = s2c.load(s2c.LAB); P = d["P_fix"]; ks = list(range(0, 1999, 8))
for off in ((0.5, 0.5), (-0.5, -0.5), (0.5, 0), (0, 0.5)):
    r = fuse.fuse(d, P, f"exp_off{off[0]}_{off[1]}", [0], ks, pix_off=off); p = r["meshes"]["0"]["ply"]
    print("pix_off", off, s2c.violation_rate(d, p, P), json.dumps(cmp_impl.surf_dist("sub_legacy.ply", p)), flush=True)
