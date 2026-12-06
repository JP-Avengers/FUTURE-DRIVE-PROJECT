"""systematic damage scan over keyframe viewpoints: what pixels change, and where. python v5.py LAB|COR out_dir step"""
import sys, os, json, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, cmpv
M = r"<SCRATCH>/vt2/mirror"
job = dict(LAB=r"<SCRATCH>/lab/base", COR=r"<SCRATCH>/fill/base_inmun4")[sys.argv[1]]; out = sys.argv[2]; step = int(sys.argv[3])
cam = vtc.cameras(job); N = len(cam["ids"]); w, h, fx, fy, cx, cy = cam["K"]; W, H = 320, 240; sc = W / w
G, before, both = cmpv.scenes(job, out); _, _, mo = cmpv.scenes(job, out, backdrop=False); _, _, bo = cmpv.scenes(job, out, sheets=False)
sp = os.path.join(out, "sheet_000.npz"); s = np.load(sp)["v"].astype(np.float64) if os.path.exists(sp) else None
# white % exactly as cmpv does it (every N//150-th keyframe, 160x120)
cnt = np.zeros(4); n = 0; views = 0
for k in range(0, N, max(1, N // 150)):
    for i, sn in enumerate((before, mo, bo, both)): cnt[i] += (~sn.view(cam["T"][k], cam["K"], (160, 120))[1]).sum()
    n += 160 * 120; views += 1
print("cmpv-style white %: views", views, dict(zip(("before", "mirror_only", "backdrop_only", "both"), np.round(100 * cnt / n, 3))))
tot = dict(px=0, mir_in=0, mir_out_newwhite=0, mir_out_filled=0, mir_out_recolour=0, bd_on_nonwhite=0, wb=0, wm=0, wa=0); worst = []; worstb = []
for k in range(0, N, step):
    T = cam["T"][k]; ib, hb, zb = before.view(T, cam["K"], (W, H)); im, hm, zm = mo.view(T, cam["K"], (W, H)); ia, ha, za = both.view(T, cam["K"], (W, H))
    ch = (np.abs(ib.astype(int) - im.astype(int)).max(-1) > 12) | (hb != hm); mask = np.zeros((H, W), np.uint8)
    if s is not None:
        X = (s - T[:3, 3]) @ T[:3, :3]
        if (X[:, 2] > 0.1).all():
            uv = np.stack([(X[:, 0] / X[:, 2] * fx + cx + .5) * sc - .5, (X[:, 1] / X[:, 2] * fy + cy + .5) * sc - .5], 1)
            if np.abs(uv).max() < 5000: cv2.fillConvexPoly(mask, np.round(uv).astype(np.int32), 1); mask = cv2.dilate(mask, np.ones((5, 5), np.uint8))
    inn = ch & (mask > 0); o = ch & (mask == 0); nw = o & hb & ~hm; fl = o & ~hb & hm; rc = o & hb & hm
    bd = (np.abs(im.astype(int) - ia.astype(int)).max(-1) > 12) & hm                  # backdrop changed a pixel that already showed scan
    tot["px"] += W * H; tot["mir_in"] += int(inn.sum()); tot["mir_out_newwhite"] += int(nw.sum()); tot["mir_out_filled"] += int(fl.sum()); tot["mir_out_recolour"] += int(rc.sum()); tot["bd_on_nonwhite"] += int(bd.sum())
    tot["wb"] += int((~hb).sum()); tot["wm"] += int((~hm).sum()); tot["wa"] += int((~ha).sum())
    if o.sum(): worst.append((int(o.sum()), k, int(nw.sum()), int(rc.sum())))
    if bd.sum(): worstb.append((int(bd.sum()), k))
print("views", len(range(0, N, step)), {k: (v, round(100 * v / tot["px"], 4)) for k, v in tot.items() if k != "px"})
print("views where the mirror fix changes pixels OUTSIDE the patch (changed px, keyframe, newly white, recoloured):", sorted(worst, reverse=True)[:12], "count", len(worst))
print("views where the backdrop changes pixels that already showed scan:", sorted(worstb, reverse=True)[:8], "count", len(worstb))
