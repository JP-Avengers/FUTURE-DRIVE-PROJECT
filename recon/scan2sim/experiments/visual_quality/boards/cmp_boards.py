"""전후 그림(작게): 실제 사진 | A | B.  python cmp3.py <작업> <출력A> <출력B> <그림> <라벨A> <라벨B> [--w=폭] 키프레임들"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt, cmpv
W = next((int(a[4:]) for a in sys.argv if a.startswith("--w=")), 480); H = W * 3 // 4
job, a, b, png, la, lb = [x for x in sys.argv[1:] if not x.startswith("--")][:6]; ks = [int(x) for x in [x for x in sys.argv[1:] if not x.startswith("--")][6:]]
_, _, sa = cmpv.scenes(job, a); _, _, sb = cmpv.scenes(job, b); cam = vtc.cameras(job)
fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); rows = []
for k in ks:
    ph = cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA); g = np.full((H, 4, 3), 40, np.uint8)
    rows.append(np.hstack([cmpv.label(ph, f"photo #{k}"), g, cmpv.label(sa.view(cam["T"][k], cam["K"], (W, H))[0], la), g, cmpv.label(sb.view(cam["T"][k], cam["K"], (W, H))[0], lb)]))
cv2.imwrite(png, np.vstack(rows)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85])
