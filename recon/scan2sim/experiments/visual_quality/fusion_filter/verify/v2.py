import os
import sys, time, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, r"<SCRATCH>/vt2/fusion_filter")
import s2c, fuse
d = s2c.load(s2c.LAB); P = d["P_fix"]
t=time.time(); s2c.build_mesh(d, P, "e_out2"); te=time.time()-t
t=time.time(); r = fuse.fuse(d, P, "t_out2", [3], pix_off=(0.5,0.5), log=lambda *a: None); tt=time.time()-t
print(json.dumps(dict(tensor_total_s=round(tt,1), tensor_integrate_s=r["integrate_s"], engine_s=round(te,1))))
