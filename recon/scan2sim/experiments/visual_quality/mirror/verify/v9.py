import sys, os, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, vt, cmpv
M = r"<SCRATCH>/vt2/mirror"; COR = r"<SCRATCH>/fill/base_inmun4"
cam = vtc.cameras(COR); ks = [int(a) for a in sys.argv[2:]]; G, before, after = cmpv.scenes(COR, M + "/out_cor"); W, H = 800, 600
fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); rows = []
for k in ks:
    ph = cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA); ib, hb, zb = before.view(cam["T"][k], cam["K"], (W, H)); ia, ha, za = after.view(cam["T"][k], cam["K"], (W, H))
    cov = hb & (za < zb - 0.02); print(k, "white before %.1f%% after %.1f%% | scan pixels now covered by the backdrop %.1f%% (median %.2f m in front)" % (100 * (~hb).mean(), 100 * (~ha).mean(), 100 * cov.mean(), float(np.median((zb - za)[cov])) if cov.any() else 0))
    mk = ia.copy(); mk[cov] = (0.5 * mk[cov] + 0.5 * np.array([255, 0, 255])).astype(np.uint8)
    rows.append(np.hstack([cmpv.label(ph, f"photo #{k}"), cmpv.label(ib, "before"), cmpv.label(ia, "after (backdrop)"), cmpv.label(mk, "magenta = scan covered by backdrop")]))
cv2.imwrite(sys.argv[1], np.vstack(rows)[:, :, ::-1])
