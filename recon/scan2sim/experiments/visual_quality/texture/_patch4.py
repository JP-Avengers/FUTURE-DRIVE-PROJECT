p = "proj_B2.py"; s = open(p, encoding="utf-8").read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a; s = s.replace(a, b)
rep('RW, RH = 480, 360', 'RW, RH = 960, 720')
rep('np.ones((5, 5), np.uint8)), cv2.erode(zr, np.ones((5, 5), np.uint8))', 'np.ones((9, 9), np.uint8)), cv2.erode(zr, np.ones((9, 9), np.uint8))')
rep('    m = (np.abs(zr[vr, ur] - zi) < 0.02 + 0.01 * zi) & ~edge[vr, ur]; i, u, v, zi = i[m], u[m], v[m], zi[m]\n',
    '    dirv = t - X[i]; dist = np.linalg.norm(dirv, axis=1); cosv = (dirv * Nt[i]).sum(1) / np.maximum(dist, 1e-6); slack = 1.0 / np.maximum(cosv, 0.3)     # slanted surface: depth changes fast inside one pixel\n'
    '    m = (cosv > 0.2) & (np.abs(zr[vr, ur] - zi) < (0.02 + 0.01 * zi) * slack) & ~edge[vr, ur]; i, u, v, zi, cosv, slack = i[m], u[m], v[m], zi[m], cosv[m], slack[m]\n')
rep('m = (dd <= 0) | (np.abs(dd - zi) < 0.04 + 0.01 * zi); conf = np.where(dd[m] > 0, 1.0, 0.4).astype(np.float32); i, u, v, zi = i[m], u[m], v[m], zi[m]\n',
    'm = (dd <= 0) | (np.abs(dd - zi) < (0.04 + 0.01 * zi) * slack); conf = np.where(dd[m] > 0, 1.0, 0.4).astype(np.float32); i, u, v, zi, cosv = i[m], u[m], v[m], zi[m], cosv[m]\n')
rep('    dirv = t - X[i]; dist = np.linalg.norm(dirv, axis=1); cosv = (dirv * Nt[i]).sum(1) / np.maximum(dist, 1e-6); m = cosv > 0.2\n    i, u, v, zi, cosv, conf = i[m], u[m], v[m], zi[m], cosv[m], conf[m]\n', '')
open(p, "w", encoding="utf-8").write(s); print("ok")
