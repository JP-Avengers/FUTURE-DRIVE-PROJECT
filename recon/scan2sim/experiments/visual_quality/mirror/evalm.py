"""Measure the repair: white pixels (whole capture, with common/cmpv.py scenes) and, inside each mirror rectangle, white + 'looking into the wall' pixels.
python evalm.py <job> <out> [keyframes for the picture ...]"""
import os, sys, json, pickle, shutil, numpy as np, cv2
import mir
from mir import vt, vtc
import cmpv
job, out = sys.argv[1:3]; out = out.replace("\\", "/").rstrip("/"); base = os.path.join(os.path.dirname(out), os.path.basename(out)); ks = [int(a) for a in sys.argv[3:] if not a.startswith("--")]; tag = "_cmp4"
D = pickle.load(open(os.path.join(out, "det.pkl"), "rb")); cam = vtc.cameras(job); N = len(cam["ids"]); K = cam["K"]
bo = out.rstrip("/\\") + "_backdrop_only"; os.makedirs(bo, exist_ok=True); shutil.copy(os.path.join(out, "backdrop.npz"), bo)
G, before, after = cmpv.scenes(job, out); _, _, after_nobd = cmpv.scenes(job, out, backdrop=False); _, _, bd_only = cmpv.scenes(job, bo)
res = {}
# 1) whole capture, same sampling as cmpv.py (every N//150-th keyframe, 160x120)
perk_white = []; w = dict(before=0, backdrop_only=0, backdrop_and_mirror=0, mirror_only_no_backdrop=0); n = 0
for k in range(0, N, max(1, N // 150)):
    for name, sc in (("before", before), ("backdrop_only", bd_only), ("backdrop_and_mirror", after), ("mirror_only_no_backdrop", after_nobd)):
        _, h, _ = sc.view(cam["T"][k], K, (160, 120)); w[name] += int((~h).sum())
        if name == "before": perk_white.append((float((~h).mean()), k))
    n += 160 * 120
res["white_pct_whole_capture"] = {a: round(100 * b / n, 3) for a, b in w.items()}
# 2) inside each mirror rectangle, from every keyframe that sees it
res["mirrors"] = []
for p, ch, r, pts, perk, rg, (nn, d) in D["keep"]:
    if rg["cls"] != "mirror": continue
    C = np.array(rg["rect_corners_scene"]); st = {a: [0, 0, 0] for a in ("before", "after_no_backdrop", "after")}; used = 0
    for q in perk:
        k = int(q[0]); T = cam["T"][k]; Xc = (C - T[:3, 3]) @ T[:3, :3]
        if (Xc[:, 2] < 0.3).any(): continue
        W, H = 256, 192; uv = np.c_[Xc[:, 0] / Xc[:, 2] * K[2] + K[4], Xc[:, 1] / Xc[:, 2] * K[3] + K[5]]
        m = np.zeros((H, W), np.uint8); cv2.fillPoly(m, [np.round(uv).astype(np.int32)], 1); m = m > 0
        if m.sum() < 40: continue
        used += 1
        # depth of the mirror plane per pixel
        u, v = np.meshgrid(np.arange(W), np.arange(H)); dc = np.stack([(u - K[4]) / K[2], (v - K[5]) / K[3], np.ones((H, W))], -1); dw = dc @ T[:3, :3].T
        zp = (d - T[:3, 3] @ nn) / np.minimum(dw @ nn, -1e-6)
        for name, sc in (("before", before), ("after_no_backdrop", after_nobd), ("after", after)):
            _, h, z = sc.view(T, K, (W, H)); st[name][0] += int(m.sum()); st[name][1] += int((m & ~h).sum()); st[name][2] += int((m & h & (z > zp + 0.10)).sum())
    res["mirrors"].append(dict(id=rg["id"], keyframes=used, **{a: dict(white_pct=round(100 * b[1] / max(b[0], 1), 2), into_wall_pct=round(100 * b[2] / max(b[0], 1), 2)) for a, b in st.items()}))
    # picture from OUTSIDE the room (behind the wall), no backdrop: phantom geometry before / after
    cen = C.mean(0); up = np.array([0, 0, 1.0]); tiles = []
    for side in (-1.2, 1.2):
        e1 = np.cross(up, nn); pos = cen - 3.0 * nn + side * e1 + 0.8 * up; z = cen - 0.6 * nn - pos; z /= np.linalg.norm(z); x = np.cross(z, up); x /= np.linalg.norm(x); y = np.cross(z, x)
        T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, pos
        a_, _, _ = before.view(T, K, (640, 480)); b_, _, _ = after_nobd.view(T, K, (640, 480)); tiles.append(np.hstack([cmpv.label(a_, "before, seen from behind the wall"), cmpv.label(b_, "after (no backdrop)")]))
    cv2.imwrite(base + f"_behind_{rg['id']}.png", np.vstack(tiles)[:, :, ::-1])
json.dump(res, open(os.path.join(out, "eval.json"), "w"), indent=1); print(json.dumps(res, indent=1))
if "--auto" in sys.argv:                                    # the 4 sampled keyframes with most white before (well apart)
    ks = []; tag = "_cmp_white"
    for wv, k in sorted(perk_white, reverse=True):
        if all(abs(k - k2) > N // 20 for k2 in ks): ks.append(k)
        if len(ks) == 4: break
    res["most_white_keyframes"] = ks
if ks:
    fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); rows = []; W, H = 800, 600
    for k in ks:
        ph = cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA); g = np.full((H, 6, 3), 40, np.uint8); row = [cmpv.label(ph, f"photo #{k}")]
        for name, sc in (("before", before), ("backdrop only", bd_only), ("backdrop + mirror", after)):
            im, h, _ = sc.view(cam["T"][k], K, (W, H)); row += [g, cmpv.label(im, f"{name}  white {100 * (~h).mean():.1f}%")]
        rows.append(np.hstack(row))
    cv2.imwrite(base + tag + ".png", np.vstack(rows)[:, :, ::-1])
