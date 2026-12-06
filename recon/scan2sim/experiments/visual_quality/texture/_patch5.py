p = "proj_B2.py"; s = open(p, encoding="utf-8").read()
a = s.index("    us, vs = np.clip(np.round(u * w_ / 1920)"); b = s.index("    if len(i) < 500: continue\n    x0, y0 = np.floor(u)")
new = """    # decided per region, not per texel (a per-texel test flickers where the disagreement sits near the limit and leaves comb patterns)
    zs = cv2.resize(zr, (w_, h_), interpolation=cv2.INTER_NEAREST); bad = ((ds > 0) & (zs > 0) & (np.abs(ds - zs) > 0.04 + 0.01 * zs)).astype(np.float32); nod = (ds <= 0).astype(np.float32)
    badm = cv2.dilate((cv2.blur(bad, (9, 9)) > 0.3).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0; nodm = cv2.blur(nod, (9, 9))
    us, vs = np.clip(np.round(u * w_ / 1920).astype(int), 0, w_ - 1), np.clip(np.round(v * h_ / 1440).astype(int), 0, h_ - 1)
    m = ~badm[vs, us]; conf = (1.0 - 0.6 * nodm[vs, us][m]).astype(np.float32); i, u, v, zi, cosv = i[m], u[m], v[m], zi[m], cosv[m]
"""
s = s[:a] + new + s[b:]; open(p, "w", encoding="utf-8").write(s); print("ok")
