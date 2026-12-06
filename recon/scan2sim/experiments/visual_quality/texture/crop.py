"""zoomed crops from saved renders: python crop.py <eval_dir> <out.png> <labels> <k> <x0,y0,x1,y1 in 960x720> [zoom=2]"""
import sys, os, cv2, numpy as np
ev, out, labs, k = sys.argv[1], sys.argv[2], sys.argv[3].split(","), int(sys.argv[4]); x0, y0, x1, y1 = [int(v) for v in sys.argv[5].split(",")]; zm = float(sys.argv[6][5:]) if len(sys.argv) > 6 else 2
r = []
for l in labs:
    im = cv2.imread(os.path.join(ev, "renders", f"{l}_{k}.png"))[y0:y1, x0:x1]; im = cv2.resize(im, None, fx=zm, fy=zm, interpolation=cv2.INTER_CUBIC); s = f"{l} #{k}"
    cv2.rectangle(im, (0, 0), (10 + 11 * len(s), 22), (0, 0, 0), -1); cv2.putText(im, s, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA); r.append(im); r.append(np.full((im.shape[0], 4, 3), 40, np.uint8))
cv2.imwrite(out, np.hstack(r[:-1]))
