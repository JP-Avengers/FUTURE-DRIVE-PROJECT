import sys, os, json, numpy as np
sys.dont_write_bytecode = True; TEX = "<SCRATCH>/vt2/texture"; sys.path.insert(0, TEX)
import txu, evalx; import s2c, cmpv
d = s2c.load(s2c.LAB); G, sc_base, sc_A = cmpv.scenes(s2c.LAB, TEX + "/A_lab"); rows = []; H = txu.HELD
for k in range(5, len(d["t"]), 15):
    K = (1920, 1440) + tuple(d["Kfull"][k]); T = d["T_scene"] @ d["P_fix"][k]; _, hA, tx = evalx.cast_view(sc_A, T, K, (160, 120)); _, hB, _ = evalx.cast_view(sc_base, T, K, (160, 120))
    rows.append((k, float((tx >= 0).mean()), float((~hA).mean()), float((~hB).mean()), len(np.unique(tx[tx >= 0]))))
r = np.array(rows); print("views", len(r), "white px % base", round(100 * r[:, 3].mean(), 2), "A", round(100 * r[:, 2].mean(), 2), "max white A", round(100 * r[:, 2].max(), 1), "at", int(r[r[:, 2].argmax(), 0]), "max white base", round(100 * r[:, 3].max(), 1))
sh = txu.sharpness(d); cand = [x for x in rows if min(abs(x[0] - h) for h in H) > 60 and sh[x[0]] > 0.6]; cand.sort(key=lambda x: -(x[1] * min(x[4], 4)))
pick = []
for x in cand:
    if all(abs(x[0] - p) > 150 for p in pick): pick.append(x[0])
    if len(pick) == 8: break
print("picked", sorted(pick), [(x[0], round(x[1], 2), x[4]) for x in rows if x[0] in pick])
