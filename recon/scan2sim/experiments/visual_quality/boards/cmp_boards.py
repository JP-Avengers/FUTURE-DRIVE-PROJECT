import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt, cmpv
job, a, b, png = sys.argv[1:5]; ks = [int(x) for x in sys.argv[5:]]
_, _, sa = cmpv.scenes(job, a); _, _, sb = cmpv.scenes(job, b); cam = vtc.cameras(job); W, H = 620, 465
fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); rows = []
for k in ks:
    ph = cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA); g = np.full((H, 4, 3), 40, np.uint8)
    rows.append(np.hstack([cmpv.label(ph, f"photo #{k}"), g, cmpv.label(sa.view(cam["T"][k], cam["K"], (W, H))[0], "before"), g, cmpv.label(sb.view(cam["T"][k], cam["K"], (W, H))[0], "after: board as flat rectangle")]))
cv2.imwrite(png, np.vstack(rows)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
