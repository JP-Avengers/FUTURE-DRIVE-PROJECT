"""close-ups around the patch: photo (outline) | before | mirror fix only | mirror fix + backdrop"""
import sys, os, json, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, vt, cmpv
M = r"<SCRATCH>/vt2/mirror"; LAB = r"<SCRATCH>/lab/base"; out = M + "/out_lab"
g = np.load("geom.npz"); s = g["s"]; cam = vtc.cameras(LAB); w, h, fx, fy, cx, cy = cam["K"]; W, H = 1600, 1200; sc = W / w
ks = [int(a) for a in sys.argv[2:]]; G, before, after = cmpv.scenes(LAB, out); _, _, after_m = cmpv.scenes(LAB, out, backdrop=False)
fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); rows = []
for k in ks:
    T = cam["T"][k]; X = (s - T[:3, 3]) @ T[:3, :3]; u, v = (X[:, 0] / X[:, 2] * fx + cx + .5) * sc - .5, (X[:, 1] / X[:, 2] * fy + cy + .5) * sc - .5
    half = max(np.ptp(u), np.ptp(v) * 4 / 3, 60) * 1.8; x0 = int(np.clip(u.mean() - half, 0, W - 2 * half)); y0 = int(np.clip(v.mean() - half * .75, 0, H - 1.5 * half)); x1, y1 = int(x0 + 2 * half), int(y0 + 1.5 * half)
    ph = cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA); ph2 = ph.copy(); cv2.polylines(ph2, [np.round(np.stack([u, v], 1)).astype(np.int32)], True, (255, 0, 0), 1, cv2.LINE_AA)
    ims = [ph, ph2] + [sn.view(T, cam["K"], (W, H))[0] for sn in (before, after_m, after)]; names = [f"photo #{k}", "photo + patch outline", "before", "mirror fix only", "mirror fix + backdrop"]
    rows.append(np.hstack([cmpv.label(cv2.resize(im[y0:y1, x0:x1], (480, 360), interpolation=cv2.INTER_LINEAR), nm) for im, nm in zip(ims, names)]))
cv2.imwrite(sys.argv[1], np.vstack(rows)[:, :, ::-1])
