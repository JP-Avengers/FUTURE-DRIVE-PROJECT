"""Photometric mirror test (our own): if the region is a mirror, each photo pixel inside it must show the real room along the REFLECTED ray.
predict = colour of the real (coloured) mesh hit by the ray reflected at the plane ; compare with the keyframe picture (zero-mean correlation)."""
import os, sys, pickle, numpy as np, cv2
import mir
from mir import vt, vtc, CELL

def region_lookup(p, ch, r, X):
    """3D points on the plane -> inside region mask?"""
    e1, e2 = vt.plane_axes(p); i = np.floor((X @ e1 - ch["x0"]) / CELL).astype(int); j = np.floor((X @ e2 - ch["y0"]) / CELL).astype(int)
    ok = (i >= 0) & (i < r.shape[1]) & (j >= 0) & (j < r.shape[0]); out = np.zeros(len(X), bool); out[ok] = r[j[ok], i[ok]]; return out

def predict(scene, cam, k, n, d, p, ch, r, mode="mirror"):
    """-> (actual grey, predicted grey, mask, actual rgb, predicted rgb) at keyframe size. mode 'through' = what the mesh shows straight through the plane (control)"""
    w, h, fx, fy, cx, cy = cam["K"]; T = cam["T"][k]; c = T[:3, 3]; R = T[:3, :3]
    u, v = np.meshgrid(np.arange(w), np.arange(h)); dc = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, float)], -1).reshape(-1, 3)
    dw = dc / np.linalg.norm(dc, axis=1, keepdims=True) @ R.T; den = dw @ n; s = (d - c @ n) / np.where(np.abs(den) > 1e-6, den, 1e-6)
    ok = (den < -0.05) & (s > 0.2) & (s < 6); X = c[None] + dw * s[:, None]; ok &= region_lookup(p, ch, r, X)
    if ok.sum() < 30: return None
    dr = dw[ok] - 2 * (dw[ok] @ n)[:, None] * n[None] if mode == "mirror" else dw[ok]
    o = X[ok] + (0.03 * n[None] if mode == "mirror" else -0.03 * n[None])
    rays = np.concatenate([o, dr], 1).astype(np.float32)
    import open3d as o3d
    a = scene.sc.cast_rays(o3d.core.Tensor(rays)); t = a["t_hit"].numpy(); img, hit = scene.shade(t, a["primitive_ids"].numpy(), a["primitive_uvs"].numpy())
    hit &= t < 9.0
    act = cv2.imread(cam["color"][k])[:, :, ::-1].astype(np.float32) / 255
    pred = np.zeros((h * w, 3), np.float32); m = np.zeros(h * w, bool); idx = np.nonzero(ok)[0]; pred[idx[hit]] = img[hit]; m[idx[hit]] = True
    return act, pred.reshape(h, w, 3), m.reshape(h, w), ok.reshape(h, w)

def ncc_shift(act, pred, m, maxs=6, sig=1.5, min_std=0.03):
    """best zero-mean correlation of grey pictures inside mask, allowing the prediction to slide +-maxs px (pose error). also per-channel colour difference"""
    g = lambda x: cv2.GaussianBlur(cv2.cvtColor(x, cv2.COLOR_RGB2GRAY), (0, 0), sig)
    mf = m.astype(np.float32); den = np.maximum(cv2.GaussianBlur(mf, (0, 0), sig), 1e-3)
    P = cv2.GaussianBlur(cv2.cvtColor(pred, cv2.COLOR_RGB2GRAY) * mf, (0, 0), sig) / den; A = g(act); best = (-2, 0, 0)
    me = cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    if me.sum() < 60: return None
    for dy in range(-maxs, maxs + 1, 2):
        for dx in range(-maxs, maxs + 1, 2):
            M = np.float32([[1, 0, dx], [0, 1, dy]]); Ps = cv2.warpAffine(P, M, (P.shape[1], P.shape[0])); ms = (cv2.warpAffine(me.astype(np.uint8), M, (P.shape[1], P.shape[0])) > 0) & me
            if ms.sum() < 0.6 * me.sum(): continue
            a, b = A[ms], Ps[ms]
            if a.std() < min_std or b.std() < min_std: continue
            cc = float(np.corrcoef(a, b)[0, 1])
            if cc > best[0]: best = (cc, dx, dy)
    a0, b0 = A[me], P[me]
    return dict(ncc=None if best[0] < -1 else round(best[0], 3), dx=best[1], dy=best[2], std_act=round(float(a0.std()), 3), std_pred=round(float(b0.std()), 3), px=int(me.sum()),
                absdiff=round(float(np.abs(act[me] - pred[me]).mean()), 3))

def photo_test(scene, cam, p, ch, r, perk, n, d, max_k=12, dbg=None, min_std=0.03):
    """keyframes that see most of the region -> median correlation (mirror prediction) and the control (straight-through prediction)"""
    pk = sorted([q for q in perk if q[1] >= 0.6 * r.sum()], key=lambda q: -q[7] / max(q[6], 0.5)); sel = []
    for q in pk:
        if all(abs(q[0] - k2) >= 3 for k2 in sel): sel.append(int(q[0]))
        if len(sel) == max_k: break
    res = []; tiles = []
    for k in sel:
        o = predict(scene, cam, k, n, d, p, ch, r)
        if o is None: continue
        act, pred, m, ok = o
        if m.sum() < 0.5 * ok.sum(): res.append(dict(k=k, ncc=None, hit=round(float(m.sum() / ok.sum()), 2))); continue
        s = ncc_shift(act, pred, m, min_std=min_std)
        if s is None: continue
        s["k"] = k; s["hit"] = round(float(m.sum() / ok.sum()), 2)
        o2 = predict(scene, cam, k, n, d, p, ch, r, "through")
        if o2 is not None and o2[2].sum() >= 60:
            s2 = ncc_shift(o2[0], o2[1], o2[2], min_std=min_std); s["ncc_through"] = s2["ncc"] if s2 else None
        res.append(s)
        if dbg is not None and len(tiles) < 6:
            jj, ii = np.nonzero(ok); y0, y1, x0, x1 = max(0, jj.min() - 8), jj.max() + 9, max(0, ii.min() - 8), ii.max() + 9
            a = (act[y0:y1, x0:x1] * 255).astype(np.uint8); b = (np.where(m[..., None], pred, 1.0)[y0:y1, x0:x1] * 255).astype(np.uint8); a2 = np.where(ok[..., None], act, act * 0.4)[y0:y1, x0:x1]
            t = np.hstack([cv2.resize(x, (200, 260), interpolation=cv2.INTER_NEAREST) for x in (a, (a2 * 255).astype(np.uint8), b)])
            cv2.putText(t, f"#{k} ncc {s['ncc']}", (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1, cv2.LINE_AA); tiles.append(t)
    if dbg is not None and tiles: cv2.imwrite(dbg, np.vstack(tiles)[:, :, ::-1])
    v = [s["ncc"] for s in res if s.get("ncc") is not None]; vt_ = [s["ncc_through"] for s in res if s.get("ncc_through") is not None]
    return dict(views=len(res), scored=len(v), ncc_median=round(float(np.median(v)), 2) if v else None, ncc_min=round(float(np.min(v)), 2) if v else None, ncc_max=round(float(np.max(v)), 2) if v else None,
                ncc_through_median=round(float(np.median(vt_)), 2) if vt_ else None, detail=res)

if __name__ == "__main__":
    job, out = sys.argv[1:3]
    D = pickle.load(open(os.path.join(out, "det.pkl"), "rb")); G = vtc.read_prims(vtc.usd_path(job)); cam = vtc.cameras(job)
    scene = vtc.Scene(vtc.base_parts(G, ("Visual",)))
    for p, ch, r, pts, perk, res in D["keep"]:
        o = photo_test(scene, cam, p, ch, r, perk, p["n"], p["d"], dbg=os.path.join(out, f"photo_{res['id']}.png"))
        print(f"#{res['id']:2d} {res['cls']:17s} views {o['views']} scored {o['scored']} ncc med {o['ncc_median']} min {o['ncc_min']} max {o['ncc_max']}  through-control {o['ncc_through_median']}  ", [(s['k'], s.get('ncc'), s.get('std_act'), s.get('std_pred')) for s in o["detail"][:6]])
