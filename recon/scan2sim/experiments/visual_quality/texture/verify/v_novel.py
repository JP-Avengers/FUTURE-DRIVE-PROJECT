"""verifier: viewpoints that are NOT capture poses (camera moved and turned) - base | A | B2. No photo exists for these; look for gaps, holes, seams."""
import sys, os, numpy as np, cv2
sys.dont_write_bytecode = True; TEX = "<SCRATCH>/vt2/texture"; sys.path.insert(0, TEX)
import txu, evalx; import s2c, cmpv
d = s2c.load(s2c.LAB); G, sc_base, sc_A = cmpv.scenes(s2c.LAB, TEX + "/A_lab"); b = np.load(TEX + "/A_lab/backdrop.npz"); sc_B = evalx.uv_scene(G, TEX + "/B_lab/own3_f200", d["T_scene"], [(b["v"], b["f"], b["c"], None, -1)])
def move(T, dxyz, yaw_deg):
    a = np.radians(yaw_deg); Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]); T2 = T.copy(); T2[:3, :3] = Rz @ T[:3, :3]; T2[:3, 3] = T[:3, 3] + np.array(dxyz); return T2
rows = []; size = (800, 600)
for k, dxyz, yaw in ((0, (0, 0, 0.5), 30), (1278, (0, 0, -0.6), -35), (1446, (0.5, 0.5, 0.3), 40), (1032, (0, 0, -0.5), 60)):
    T = move(d["T_scene"] @ d["P_fix"][k], dxyz, yaw); K = (1920, 1440) + tuple(d["Kfull"][k]); r = []
    for l, sc in (("base", sc_base), ("A", sc_A), ("B2", sc_B)):
        img, hit, tx = evalx.cast_view(sc, T, K, size); r.append(cmpv.label(img, f"{l} from #{k} moved {dxyz} yaw {yaw}")); print(k, l, "no-hit px %", round(100 * float((~hit).mean()), 2))
    rows.append(np.hstack(r))
cv2.imwrite("novel.png", np.vstack(rows)[:, :, ::-1])
