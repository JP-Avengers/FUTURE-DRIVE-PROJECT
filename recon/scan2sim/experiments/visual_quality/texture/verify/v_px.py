import sys, numpy as np
sys.dont_write_bytecode = True; TEX = "<SCRATCH>/vt2/texture"; sys.path.insert(0, TEX)
import txu, evalx; import s2c, cmpv
d = s2c.load(s2c.LAB); G, sc_base, sc_A = cmpv.scenes(s2c.LAB, TEX + "/A_lab")
def pts(k, px):
    w, h, fx, fy, cx, cy = (1920, 1440) + tuple(d["Kfull"][k]); T = d["T_scene"] @ d["P_fix"][k]; s = 960 / w; out = []
    for x, y in px:
        dc = np.array([((x + .5) / s - .5 - cx) / fx, ((y + .5) / s - .5 - cy) / fy, 1.0]); dd = (dc / np.linalg.norm(dc)) @ T[:3, :3].T
        t, pid, buv = sc_A.cast(T[:3, 3], dd[None, None].astype(np.float32)); out.append(T[:3, 3] + dd * float(t[0, 0]))
    return np.array(out)
for name, k, a, b in (("1580 floor joint: break between two segments of the same joint", 1580, (692, 362), (652, 360)), ("1776 ceiling light: width of the grey piece over the lamp corner", 1776, (662, 185), (700, 185)), ("1776: 3 px", 1776, (818, 150), (821, 150)), ("1580: 3 px", 1580, (692, 362), (695, 362))):
    p = pts(k, [a, b]); print(name, "->", round(100 * float(np.linalg.norm(p[0] - p[1])), 1), "cm ; distance from camera", round(float(np.linalg.norm(p[0] - (d["T_scene"] @ d["P_fix"][k])[:3, 3])), 2), "m")
