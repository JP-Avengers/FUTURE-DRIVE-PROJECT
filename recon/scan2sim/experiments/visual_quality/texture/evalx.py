"""Fair test: render every candidate from the held-out keyframe poses and compare with the real photo.
python evalx.py <job> <out_dir> <A_dir> label=kind:path ...     kind: base | A | uv (folder with albedo.jpg, mesh_uv.npz one level up) | ply (vertex colours, map frame)
optional: ks=0,79,...  size=960"""
import sys, os, json, glob, numpy as np, cv2
import txu; import s2c, vtc, cmpv
from skimage.metrics import structural_similarity
def cast_view(sc, T, K, size):
    w, h, fx, fy, cx, cy = K; W, H = size; s = W / w
    u, v = np.meshgrid((np.arange(W) + .5) / s - .5, (np.arange(H) + .5) / s - .5); dc = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], -1)
    dd = (dc / np.linalg.norm(dc, axis=-1, keepdims=True)) @ T[:3, :3].T; t, pid, buv = sc.cast(T[:3, 3], dd.astype(np.float32)); img, hit = sc.shade(t, pid, buv)
    tx = np.full(hit.shape, -1, np.int32); tx[hit] = sc.TX[pid[hit]]
    return (np.clip(img, 0, 1) * 255).astype(np.uint8), hit, tx
def uv_scene(G, path, T_scene, extra=()):
    z = np.load(os.path.join(os.path.dirname(path.rstrip("/")), "mesh_uv.npz")); V = z["V"] @ T_scene[:3, :3].T + T_scene[:3, 3]; F = z["F"]
    tex = cv2.imread(os.path.join(path, "albedo.jpg"))[:, :, ::-1]
    parts = [(V[F].reshape(-1, 3).astype(np.float32), np.arange(3 * len(F)).reshape(-1, 3), None, z["uv"].reshape(-1, 2), 0)] + vtc.base_parts(G, ("FloorFill", "FloorPatch")) + list(extra)
    return vtc.Scene(parts, [tex])
MET = ("ssim", "gmc", "ncc8", "sharp", "e_rec", "e_pre", "e_f1", "e_ratio")
def gray(a): return cv2.cvtColor(a, cv2.COLOR_RGB2GRAY).astype(np.float32) / 255
def gmag(g):
    g = cv2.GaussianBlur(g, (0, 0), 1.0); return np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))
def metrics(ph, rd, mask, patch=48, srch=8):
    m = cv2.erode(mask.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
    if m.sum() < 2000: return None
    g1, g2 = gray(ph), gray(rd); S = structural_similarity(g1, g2, data_range=1.0, gaussian_weights=True, sigma=1.5, use_sample_covariance=False, full=True)[1]
    a, b = gmag(g1), gmag(g2); H, W = g1.shape; n0, ns = [], []
    for y in range(srch, H - patch - srch, patch):
        for x in range(srch, W - patch - srch, patch):
            if m[y:y + patch, x:x + patch].mean() < 0.95 or g1[y:y + patch, x:x + patch].std() < 0.02: continue      # only patches where the photo has something to see
            r = cv2.matchTemplate(g1[y - srch:y + patch + srch, x - srch:x + patch + srch], g2[y:y + patch, x:x + patch], cv2.TM_CCOEFF_NORMED)
            r = np.nan_to_num(r, nan=0.0, posinf=0.0, neginf=0.0); n0.append(float(r[srch, srch])); ns.append(float(r.max()))
    # edges: same thresholds for photo and render (from the photo); an edge counts as matched if the other picture has one within 3 px (about 1 cm at 2 m)
    def sob(g): g = cv2.GaussianBlur((g * 255).astype(np.uint8), (0, 0), 1.2); return cv2.Sobel(g, cv2.CV_16S, 1, 0), cv2.Sobel(g, cv2.CV_16S, 0, 1)
    dx1, dy1 = sob(g1); dx2, dy2 = sob(g2); hi = max(float(np.percentile(np.hypot(dx1[m], dy1[m]), 93)), 24.0)
    e1 = (cv2.Canny(dx1, dy1, 0.4 * hi, hi, L2gradient=True) > 0) & m; e2 = (cv2.Canny(dx2, dy2, 0.4 * hi, hi, L2gradient=True) > 0) & m; k7 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    n1 = cv2.dilate(e1.astype(np.uint8), k7) > 0; n2 = cv2.dilate(e2.astype(np.uint8), k7) > 0
    rec = float((e1 & n2).sum() / max(e1.sum(), 1)); pre = float((e2 & n1).sum() / max(e2.sum(), 1)); f1 = 2 * pre * rec / max(pre + rec, 1e-9)
    return dict(e_rec=rec, e_pre=pre, e_f1=f1, e_ratio=float(e2.sum() / max(e1.sum(), 1)), ssim=float(S[m].mean()), gmc=float(np.corrcoef(a[m], b[m])[0, 1]), sharp=float(b[m].mean() / max(a[m].mean(), 1e-6)),
                ncc0=float(np.mean(n0)) if n0 else None, ncc8=float(np.mean(ns)) if ns else None, patches=len(n0), px=int(m.sum()))
if __name__ == "__main__":
    job, out, A_dir = sys.argv[1:4]; spec = [a for a in sys.argv[4:] if "=" in a and ":" in a.split("=", 1)[1]]; kw = dict(a.split("=", 1) for a in sys.argv[4:] if a not in spec)
    ks = [int(x) for x in kw["ks"].split(",")] if "ks" in kw else txu.HELD; W = int(kw.get("size", 960)); size = (W, W * 3 // 4); os.makedirs(os.path.join(out, "renders"), exist_ok=True)
    d = s2c.load(job); G, sc_base, sc_A = cmpv.scenes(job, A_dir); b = np.load(os.path.join(A_dir, "backdrop.npz")); bd = [(b["v"], b["f"], b["c"], None, -1)]
    T_scene = d["T_scene"]; cands = []
    for a in spec:
        label, rest = a.split("=", 1); kind, path = rest.split(":", 1)
        if kind == "base": cands.append((label, sc_base))
        elif kind == "A": cands.append((label, sc_A))
        elif kind == "uv": cands.append((label, uv_scene(G, path, T_scene, bd)))
        elif kind == "ply":
            m = __import__("open3d").io.read_triangle_mesh(path); V = np.asarray(m.vertices) @ T_scene[:3, :3].T + T_scene[:3, 3]
            cands.append((label, vtc.Scene([(V.astype(np.float32), np.asarray(m.triangles), np.asarray(m.vertex_colors, np.float32), None, -1)] + vtc.base_parts(G, ("FloorFill", "FloorPatch")))))
    fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks]); res = {}; rows_out = {}
    for k in ks:
        ph = cv2.resize(fr[int(d["row"][k])], size, interpolation=cv2.INTER_AREA); K = (1920, 1440) + tuple(d["Kfull"][k]); T = T_scene @ d["P_fix"][k]
        _, hitA, txA = cast_view(sc_A, T, K, size); R = {}; common = np.ones(size[::-1], bool)
        _, hitB, _ = cast_view(sc_base, T, K, size); common &= hitB & hitA
        for label, sc in cands:
            img, hit, tx = cast_view(sc, T, K, size); R[label] = img; common &= hit; cv2.imwrite(os.path.join(out, "renders", f"{label}_{k}.png"), img[:, :, ::-1])
        cv2.imwrite(os.path.join(out, "renders", f"photo_{k}.png"), ph[:, :, ::-1])
        plane = common & (txA >= 0); other = common & (txA < 0); res[k] = {}
        for label, _ in cands:
            res[k][label] = dict(all=metrics(ph, R[label], common), plane=metrics(ph, R[label], plane), other=metrics(ph, R[label], other))
        res[k]["_px"] = dict(common_pct=round(100 * float(common.mean()), 1), plane_pct=round(100 * float(plane.mean()), 1), other_pct=round(100 * float(other.mean()), 1))
        row = [cmpv.label(ph, f"photo #{k}")] + [cmpv.label(R[l], l) for l, _ in cands]; g = np.full((size[1], 6, 3), 40, np.uint8)
        cv2.imwrite(os.path.join(out, f"view_{k}.png"), np.hstack(sum([[x, g] for x in row], [])[:-1])[:, :, ::-1])
    # table: mean over views
    summ = {}
    for label, _ in cands:
        summ[label] = {}
        for reg in ("all", "plane", "other"):
            vals = [res[k][label][reg] for k in ks if res[k][label][reg]]
            summ[label][reg] = {m: round(float(np.mean([v[m] for v in vals if v[m] is not None])), 4) for m in MET} if vals else None
    json.dump(dict(views=ks, size=size, summary=summ, per_view={str(k): v for k, v in res.items()}), open(os.path.join(out, "metrics.json"), "w"), indent=1)
    for reg in ("plane", "other", "all"):
        print(f"--- region {reg}  (mean of {len(ks)} held-out views)   " + "  ".join(f"{m:>6s}" for m in MET))
        for label, _ in cands:
            s = summ[label][reg]; print(f"   {label:14s} " + ("  ".join(f"{s[m]:6.3f}" for m in MET) if s else "-"))
