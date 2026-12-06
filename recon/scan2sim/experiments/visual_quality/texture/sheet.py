"""contact sheet from saved renders: python sheet.py <eval_dir> <out.png> <labels comma> <ks comma> [w=640]"""
import sys, os, cv2, numpy as np
ev, out, labs, ks = sys.argv[1], sys.argv[2], sys.argv[3].split(","), [int(x) for x in sys.argv[4].split(",")]; w = int(sys.argv[5][2:]) if len(sys.argv) > 5 else 640
rows = []
for k in ks:
    r = []
    for l in labs:
        im = cv2.resize(cv2.imread(os.path.join(ev, "renders", f"{l}_{k}.png")), (w, w * 3 // 4), interpolation=cv2.INTER_AREA); s = f"{l} #{k}"
        cv2.rectangle(im, (0, 0), (10 + 11 * len(s), 22), (0, 0, 0), -1); cv2.putText(im, s, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA); r.append(im)
    rows.append(np.hstack(r))
cv2.imwrite(out, np.vstack(rows))
