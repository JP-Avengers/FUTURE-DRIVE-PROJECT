p = "<SCRATCH>/vt2/texture/proj_B2.py"; s = open(p, encoding="utf-8").read()
old = "    col = cv2.remap(im, u.astype(np.float32)[None], v.astype(np.float32)[None], cv2.INTER_LINEAR)[0].astype(np.float32) / 255\n"
new = """    x0, y0 = np.floor(u).astype(np.int32), np.floor(v).astype(np.int32); ax, ay = (u - x0).astype(np.float32)[:, None], (v - y0).astype(np.float32)[:, None]
    col = ((im[y0, x0] * (1 - ax) + im[y0, x0 + 1] * ax) * (1 - ay) + (im[y0 + 1, x0] * (1 - ax) + im[y0 + 1, x0 + 1] * ax) * ay).astype(np.float32) / 255
"""
assert old in s; open(p, "w", encoding="utf-8").write(s.replace(old, new)); print("ok")
