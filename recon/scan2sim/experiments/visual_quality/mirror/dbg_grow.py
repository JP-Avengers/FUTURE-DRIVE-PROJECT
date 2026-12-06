import os, sys, pickle, numpy as np, cv2
from scipy import ndimage as ndi
import mirror
from mir import vt, vtc, CELL
out, rid = sys.argv[1], int(sys.argv[2]); D = pickle.load(open(os.path.join(out, "det.pkl"), "rb")); p, ch, r, pts, perk, res, pl = D["keep"][rid]
ag, thr, frt, nod = [ndi.uniform_filter(a.astype(np.float32), 3) for a in ch["cnt"]]; seen = ag + thr + nod; rho = ag / np.maximum(seen, 1e-3)
x0, y0, x1, y1 = res["bbox_cells"]; pad = 20; sl = (slice(max(0, y0 - pad), y1 + pad), slice(max(0, x0 - pad), x1 + pad))
cm = lambda a, mx: cv2.applyColorMap((np.clip(a / mx, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
ref = (np.clip(vtc.lin2srgb(ch["ref"]), 0, 1) * 255).astype(np.uint8)[:, :, ::-1]
props = mirror.propose(ch); seedr = [q[0] for q in props if (q[0] & r).any()][0]
ims = [("mesh", ref), ("rho=agree share", cm(rho, 1)), ("seen /60", cm(seen, 60)), ("agree/60", cm(ag, 60)), ("nodepth/60", cm(nod, 60)), ("through/60", cm(thr, 60)), ("front/60", cm(frt, 60)), ("seed", np.dstack([seedr * 255] * 3).astype(np.uint8)), ("grown", np.dstack([r * 255] * 3).astype(np.uint8))]
row = []
for s, im in ims:
    im = cv2.resize(np.ascontiguousarray(im[sl][::-1]), None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST); cv2.putText(im, s, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA); row.append(im)
cv2.imwrite(os.path.join(out, f"grow_{rid}.png"), np.hstack(row))
# profiles through the middle
jm, im_ = (y0 + y1) // 2, (x0 + x1) // 2
print("row profile (x) rho:", np.round(rho[jm, max(0, x0 - 10):x1 + 10], 2).tolist())
print("row profile nod:", np.round(nod[jm, max(0, x0 - 10):x1 + 10], 0).tolist())
print("row profile ag:", np.round(ag[jm, max(0, x0 - 10):x1 + 10], 0).tolist())
print("col profile (z) rho:", np.round(rho[max(0, y0 - 10):y1 + 10, im_], 2).tolist())
print("col profile nod:", np.round(nod[max(0, y0 - 10):y1 + 10, im_], 0).tolist())
print("col profile ag:", np.round(ag[max(0, y0 - 10):y1 + 10, im_], 0).tolist())
print("col profile frt:", np.round(frt[max(0, y0 - 10):y1 + 10, im_], 0).tolist())
