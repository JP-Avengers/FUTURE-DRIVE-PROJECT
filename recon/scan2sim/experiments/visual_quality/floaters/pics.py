"""pictures for floater removal.  usage: pics.py <lab|cor> <out_dir_of_clean> <removed.ply-like tag> [ks...]
  1) before_after.png : [photo | before | after | pixels that differ between before and after (red)]
  2) removed_only.png : [removed pieces alone (black background) | before render with the removed pieces circled in red]
  3) gallery.png      : for N removed pieces: [photo crop | before crop | before crop, piece red | after crop]
"""
import sys, os, numpy as np, cv2, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
tag, outd, what = sys.argv[1], sys.argv[2], sys.argv[3]               # what = name of the "removed" ply inside outd (removed.ply / dropped.ply)
ks = [int(x) for x in sys.argv[4:]] or ([79, 1446, 1032, 1776] if tag == "lab" else [100, 500, 900, 1300])
job = {"lab": s2c.LAB, "cor": s2c.CORRIDOR}[tag]; d = s2c.load(job); P = d["P_fix"]; K = d["K"]; w, h, fx, fy, cx, cy = K
base = job + "/build/mesh_raw.ply"; kept_p = os.path.join(outd, "clean.ply") if what == "removed.ply" else os.path.join(outd, "kept.ply")
S_before = s2c.scene_from_ply(base); S_after = s2c.scene_from_ply(kept_p)
rem = o3d.io.read_triangle_mesh(os.path.join(outd, what)); Vr = np.asarray(rem.vertices); Fr = np.asarray(rem.triangles)
S_rem = s2c.Scene(Vr, Fr, np.asarray(rem.vertex_colors)) if len(Fr) else None
ids, cnt, _ = rem.cluster_connected_triangles(); ids = np.asarray(ids); cnt = np.asarray(cnt)
vlab = np.full(len(Vr), -1); vlab[Fr.ravel()] = np.repeat(ids, 3)
cen = np.array([Vr[vlab == c].mean(0) for c in range(len(cnt))]); 
def lab(img, s):
    img = img.copy(); cv2.rectangle(img, (0, 0), (10 + 11 * len(s), 24), (0, 0, 0), -1); cv2.putText(img, s, (5, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA); return img
def proj(X, T, size):
    Xc = (X - T[:3, 3]) @ T[:3, :3]; z = Xc[:, 2]; s = size[0] / w
    u = (Xc[:, 0] / np.maximum(z, 1e-3) * fx + cx + .5) * s - .5; v = (Xc[:, 1] / np.maximum(z, 1e-3) * fy + cy + .5) * s - .5; return u, v, z
# ---------------- 1+2
size = (640, 480); fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks]); rows1, rows2 = [], []
for k in ks:
    T = P[k]; photo = cv2.resize(fr[int(d["row"][k])], size, interpolation=cv2.INTER_AREA)
    a = S_before.view(T, K, size)[0]; b = S_after.view(T, K, size)[0]
    diff = (np.abs(a.astype(int) - b.astype(int)).sum(2) > 30); diff = cv2.dilate(diff.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    dimg = (a * 0.35).astype(np.uint8); dimg[diff] = (255, 0, 0)
    rows1.append(np.hstack([lab(photo, f"photo #{k}"), lab(a, "before"), lab(b, "after"), lab(dimg, f"differing pixels {100*diff.mean():.3f} %")]))
    only = S_rem.view(T, K, size)[0] if S_rem else np.ones((size[1], size[0], 3), np.uint8) * 255
    only = np.where((only == 255).all(2, keepdims=True), 0, only).astype(np.uint8)
    u, v, z = proj(Vr, T, size); ok = (z > 0.3) & (z < 6) & (u >= 0) & (u < size[0]) & (v >= 0) & (v < size[1])
    circ = (a * 0.8).astype(np.uint8).copy(); only = only.copy()
    # circle each removed piece whose centre is in view and not hidden (depth test against the before-mesh)
    _, hit, dep = S_before.view(T, K, size)
    nv = 0
    for c in range(len(cnt)):
        uc, vc, zc = proj(cen[c:c + 1], T, size)
        if not (0.3 < zc[0] < 6 and 0 <= uc[0] < size[0] and 0 <= vc[0] < size[1]): continue
        if hit[int(vc[0]), int(uc[0])] and dep[int(vc[0]), int(uc[0])] < zc[0] - 0.12: continue      # hidden behind surfaces
        nv += 1
        for img_ in (circ, only): cv2.circle(img_, (int(uc[0]), int(vc[0])), 9, (255, 0, 0) if img_ is circ else (255, 60, 60), 2, cv2.LINE_AA)
    rows2.append(np.hstack([lab(only, f"ONLY removed pieces #{k}"), lab(circ, f"before, {nv} removed pieces circled"), lab(photo, "photo")]))
cv2.imwrite(os.path.join(outd, "before_after.png"), np.vstack(rows1)[:, :, ::-1]); cv2.imwrite(os.path.join(outd, "removed_only.png"), np.vstack(rows2)[:, :, ::-1])
print("wrote before_after / removed_only")
# ---------------- 3 gallery: pick biggest-by-tris + a few random removed pieces
rng = np.random.default_rng(1); order = np.argsort(-cnt)
pick = list(order[:int(os.environ.get("NTOP", 7))]) + [int(x) for x in rng.permutation(order[int(os.environ.get("NTOP", 7)):])[:int(os.environ.get("NRND", 5))]]
D = {}
def best_frame(c):
    X = cen[c]; best = None
    for k in range(0, len(P), 3):
        Xc = (X - P[k][:3, 3]) @ P[k][:3, :3]
        if not (0.6 < Xc[2] < 3.0): continue
        u, v = Xc[0] / Xc[2] * fx + cx, Xc[1] / Xc[2] * fy + cy
        if not (40 < u < w - 40 and 40 < v < h - 40): continue
        dk = D.get(k)
        if dk is None: dk = D[k] = s2c.depth(d, k)
        dd = dk[int(v), int(u)]
        if dd > 0.3 and abs(dd - Xc[2]) > 0.25: continue                     # something else in front
        sc = np.hypot(u - w / 2, v - h / 2) + 30 * abs(Xc[2] - 1.5)
        if best is None or sc < best[0]: best = (sc, k)
    return None if best is None else best[1]
sel = [(c, best_frame(c)) for c in pick]; sel = [(c, k) for c, k in sel if k is not None]
fr2 = s2c.read_frames(d["video"], [d["row"][k] for _, k in sel]); big = (1280, 960); CR = 160; tiles = []
for c, k in sel:
    T = P[k]; photo = cv2.resize(fr2[int(d["row"][k])], big, interpolation=cv2.INTER_AREA)
    a = S_before.view(T, K, big)[0]; b = S_after.view(T, K, big)[0]; r = S_rem.view(T, K, big)[0]
    u, v, z = proj(cen[c:c + 1], T, big); u, v = int(u[0]), int(v[0]); x0, y0 = min(max(u - CR, 0), big[0] - 2 * CR), min(max(v - CR, 0), big[1] - 2 * CR)
    # mark the piece itself (its own pixels) red in a copy of the before render
    m = (r != 255).any(2); red = a.copy(); red[m] = (255, 0, 0)
    ext = Vr[vlab == c]; sz = (ext.max(0) - ext.min(0)) * 100
    crops = [x[y0:y0 + 2 * CR, x0:x0 + 2 * CR] for x in (photo, a, red, b)]
    crops = [cv2.resize(x, (240, 240), interpolation=cv2.INTER_AREA) for x in crops]
    crops[0] = lab(crops[0], f"#{k} {int(cnt[c])} tri {sz.max():.0f}cm"); crops[1] = lab(crops[1], "before"); crops[2] = lab(crops[2], "piece red"); crops[3] = lab(crops[3], "after")
    tiles.append(np.hstack(crops))
if tiles:
    ncol = 2; tiles += [np.zeros_like(tiles[0])] * (-len(tiles) % ncol)
    cv2.imwrite(os.path.join(outd, "gallery.png"), np.vstack([np.hstack(tiles[i:i + ncol]) for i in range(0, len(tiles), ncol)])[:, :, ::-1])
print("gallery tiles", len(sel))
