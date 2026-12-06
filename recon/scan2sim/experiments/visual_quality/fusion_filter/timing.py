import os
import sys, time, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c, fuse
d = s2c.load(s2c.LAB); P = d["P_fix"]; res = []
for i in range(2):
    t = time.time(); s2c.build_mesh(d, P, f"time_engine{i}"); te = time.time() - t
    t = time.time(); r = fuse.fuse(d, P, f"time_tensor{i}", [0, 3], None, pix_off=(.5, .5), log=lambda s: None); tt = time.time() - t
    res.append(dict(engine_s=round(te, 1), tensor_s=round(tt, 1), tensor_integrate_s=r["integrate_s"], tensor_total_with_two_extractions_and_ply_write_s=r["total_s"]))
    print(res[-1], flush=True)
json.dump(res, open("timing.json", "w"))
