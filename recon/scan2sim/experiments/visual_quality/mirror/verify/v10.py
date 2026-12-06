import os
"""how much scan that was visible from the keyframe viewpoints is now hidden behind the backdrop (depth test, 160x120)"""
import sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, cmpv
M = r"<SCRATCH>/vt2/mirror"
for tag, job, out, step in (("LAB", r"<SCRATCH>/lab/base", M + "/out_lab", 10), ("COR", r"<SCRATCH>/fill/base_inmun4", M + "/out_cor", 8)):
    cam = vtc.cameras(job); N = len(cam["ids"]); G, before, _ = cmpv.scenes(job, out); _, _, bo = cmpv.scenes(job, out, sheets=False); cov = []; ks = list(range(0, N, step))
    for k in ks:
        _, hb, zb = before.view(cam["T"][k], cam["K"], (160, 120)); _, ha, za = bo.view(cam["T"][k], cam["K"], (160, 120)); cov.append(float((hb & (za < zb - 0.05)).mean()))
    cov = np.array(cov); print(tag, "views", len(ks), "scan pixels hidden by the backdrop: mean %.3f%%" % (100 * cov.mean()), "| views with >1%%: %d, >5%%: %d" % ((cov > 0.01).sum(), (cov > 0.05).sum()), "| worst", [(ks[i], round(100 * cov[i], 1)) for i in np.argsort(-cov)[:8]], flush=True)
