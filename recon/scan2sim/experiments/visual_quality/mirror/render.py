"""close-up before/after pictures around the mirror patch.  python render.py <job> <out dir> <png> k1 k2 ...
row = [photo | before | after: mirror fix only | after: mirror fix + backdrop], cropped around the patch (and the full view underneath when --full)"""
import sys, os, json, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, vt, cmpv
job, out, png = sys.argv[1:4]; ks = [int(a) for a in sys.argv[4:] if not a.startswith("--")]; full = "--full" in sys.argv
G, before, after_m = cmpv.scenes(job, out, sheets=True, backdrop=False); _, _, after_b = cmpv.scenes(job, out, sheets=True, backdrop=True)
cam = vtc.cameras(job); s0 = np.load(os.path.join(out, "sheet_000.npz")); corners = s0["v"]; W, H = 1600, 1200; w, h, fx, fy, cx, cy = cam["K"]; sc = W / w
fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); rows = []
for k in ks:
    T = cam["T"][k]; X = (corners - T[:3, 3]) @ T[:3, :3]; u, v = (X[:, 0] / X[:, 2] * fx + cx + .5) * sc - .5, (X[:, 1] / X[:, 2] * fy + cy + .5) * sc - .5
    cu, cv_ = u.mean(), v.mean(); half = max(np.ptp(u), np.ptp(v) * 4 / 3) * 1.6; x0 = int(np.clip(cu - half, 0, W - 2 * half)); y0 = int(np.clip(cv_ - half * 0.75, 0, H - 1.5 * half)); x1, y1 = int(x0 + 2 * half), int(y0 + 1.5 * half)
    ph = cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA); ims = [ph] + [s.view(T, cam["K"], (W, H))[0] for s in (before, after_m, after_b)]
    names = [f"photo #{k}", "before", "after: mirror fix", "after: mirror fix + backdrop"]
    tiles = [cmpv.label(cv2.resize(im[y0:y1, x0:x1], (600, 450), interpolation=cv2.INTER_LINEAR), nm) for im, nm in zip(ims, names)]; rows.append(np.hstack(tiles))
    if full: rows.append(np.hstack([cmpv.label(cv2.resize(im, (600, 450), interpolation=cv2.INTER_AREA), nm + " (whole view)") for im, nm in zip(ims, names)]))
cv2.imwrite(png, np.vstack(rows)[:, :, ::-1])
