"""최종 전후: 실제 사진 | 지금 엔진 | 새 결과 (바로잡은 자세 + 사진 텍스쳐 판 + 배경막)"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt, cmpv
old, new, out, png = sys.argv[1:5]; ks = [int(a) for a in sys.argv[5:]]
Go = vtc.read_prims(vtc.usd_path(old)); so = vtc.Scene(vtc.base_parts(Go)); co = vtc.cameras(old)
_, _, sn = cmpv.scenes(new, out); cn = vtc.cameras(new)
W, H = 1100, 825; fr = vt.read_frames(co["video"], [co["row"][k] for k in ks]); rows = []; wo = wn = n = 0
for k in range(0, len(co["ids"]), 13):
    _, ho, _ = so.view(co["T"][k], co["K"], (160, 120)); _, hn, _ = sn.view(cn["T"][k], cn["K"], (160, 120)); wo += (~ho).sum(); wn += (~hn).sum(); n += ho.size
print("흰 화소 %%: 지금 %.2f → 새 결과 %.2f" % (100 * wo / n, 100 * wn / n))
for k in ks:
    ph = cv2.resize(fr[int(co["row"][k])], (W, H), interpolation=cv2.INTER_AREA)
    a = so.view(co["T"][k], co["K"], (W, H))[0]; b = sn.view(cn["T"][k], cn["K"], (W, H))[0]; g = np.full((H, 6, 3), 40, np.uint8)
    rows.append(np.hstack([cmpv.label(ph, f"photo #{k}"), g, cmpv.label(a, "current engine"), g, cmpv.label(b, "new: pose fix + texture + backdrop")]))
cv2.imwrite(png, np.vstack(rows)[:, :, ::-1])
