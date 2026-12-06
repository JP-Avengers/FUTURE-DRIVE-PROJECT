"""own pictures: photo | before | after (mirror fix + backdrop), viewpoints the report did not show; patch outline drawn on the real photos"""
import sys, os, json, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, vt, cmpv
M = r"<SCRATCH>/vt2/mirror"; LAB = r"<SCRATCH>/lab/base"; out = M + "/out_lab"
g = np.load("geom.npz"); s = g["s"]; cam = vtc.cameras(LAB); N = len(cam["ids"]); w, h, fx, fy, cx, cy = cam["K"]
def proj(k, X, W=800):
    T = cam["T"][k]; Xc = (X - T[:3, 3]) @ T[:3, :3]; sc = W / w
    return np.stack([(Xc[:, 0] / Xc[:, 2] * fx + cx + .5) * sc - .5, (Xc[:, 1] / Xc[:, 2] * fy + cy + .5) * sc - .5], 1), Xc[:, 2]
cands = [0, 79, 447, 815, 1032, 1183, 1278, 1446, 1650, 1776, 1919]; vis = {}
for k in range(N):
    uv, z = proj(k, s)
    if (z > 0.2).all():
        inside = ((uv[:, 0] > 0) & (uv[:, 0] < 800) & (uv[:, 1] > 0) & (uv[:, 1] < 600)).sum(); vis[k] = (int(inside), float(np.ptp(uv[:, 0])), float(z.mean()))
print("candidates seeing the patch:", {k: vis.get(k) for k in cands})
full = sorted([k for k, v in vis.items() if v[0] == 4]); print("keyframes with the whole patch in view:", len(full)); print(full)
json.dump({str(k): v for k, v in vis.items()}, open("vis.json", "w"))
if len(sys.argv) > 1:
    ks = [int(a) for a in sys.argv[2:]]; G, before, after = cmpv.scenes(LAB, out); _, _, after_m = cmpv.scenes(LAB, out, backdrop=False)
    fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); rows = []; W, H = 800, 600
    for k in ks:
        ph = cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA); uv, z = proj(k, s)
        if (z > 0.2).all(): cv2.polylines(ph, [np.round(uv).astype(np.int32)], True, (255, 0, 0), 1, cv2.LINE_AA)
        ib, hb, _ = before.view(cam["T"][k], cam["K"], (W, H)); im, hm, _ = after_m.view(cam["T"][k], cam["K"], (W, H)); ia, ha, _ = after.view(cam["T"][k], cam["K"], (W, H))
        print(k, "white before %.2f%% mirror-only %.2f%% both %.2f%%" % (100 * (~hb).mean(), 100 * (~hm).mean(), 100 * (~ha).mean()), "| pixels changed by mirror fix: %.2f%%" % (100 * (np.abs(ib.astype(int) - im.astype(int)).max(-1) > 8).mean()), "| changed by backdrop: %.2f%%" % (100 * (np.abs(im.astype(int) - ia.astype(int)).max(-1) > 8).mean()))
        rows.append(np.hstack([cmpv.label(ph, f"photo #{k} (red = patch outline)"), cmpv.label(ib, "before"), cmpv.label(ia, "after: mirror fix + backdrop")]))
    cv2.imwrite(sys.argv[1], np.vstack(rows)[:, :, ::-1])
