p = "<SCRATCH>/vt2/texture/evalx.py"; s = open(p, encoding="utf-8").read()
assert "e_rec" not in s
s = s.replace('''    return dict(ssim=float(S[m].mean()),''', '''    # edges: same thresholds for photo and render (from the photo); an edge counts as matched if the other picture has one within 3 px (about 1 cm at 2 m)
    def sob(g): g = cv2.GaussianBlur((g * 255).astype(np.uint8), (0, 0), 1.2); return cv2.Sobel(g, cv2.CV_16S, 1, 0), cv2.Sobel(g, cv2.CV_16S, 0, 1)
    dx1, dy1 = sob(g1); dx2, dy2 = sob(g2); hi = max(float(np.percentile(np.hypot(dx1[m], dy1[m]), 93)), 24.0)
    e1 = (cv2.Canny(dx1, dy1, 0.4 * hi, hi, L2gradient=True) > 0) & m; e2 = (cv2.Canny(dx2, dy2, 0.4 * hi, hi, L2gradient=True) > 0) & m; k7 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    n1 = cv2.dilate(e1.astype(np.uint8), k7) > 0; n2 = cv2.dilate(e2.astype(np.uint8), k7) > 0
    rec = float((e1 & n2).sum() / max(e1.sum(), 1)); pre = float((e2 & n1).sum() / max(e2.sum(), 1)); f1 = 2 * pre * rec / max(pre + rec, 1e-9)
    return dict(e_rec=rec, e_pre=pre, e_f1=f1, e_ratio=float(e2.sum() / max(e1.sum(), 1)), ssim=float(S[m].mean()),''')
s = s.replace('for m in ("ssim", "gmc", "sharp", "ncc0", "ncc8")} if vals', 'for m in MET} if vals').replace('for m in ("ssim", "gmc", "sharp", "ncc0", "ncc8")) if s', 'for m in MET) if s')
s = s.replace('ssim   gmc   sharp  ncc0   ncc8")', '" + "  ".join(f"{m:>6s}" for m in MET))').replace('"  ".join(f"{s[m]:.3f}"', '"  ".join(f"{s[m]:6.3f}"')
s = s.replace('def gray(a):', 'MET = ("ssim", "gmc", "ncc8", "sharp", "e_rec", "e_pre", "e_f1", "e_ratio")\ndef gray(a):')
open(p, "w", encoding="utf-8").write(s); print("patched", s.count("MET"))
