"""Mirror detection experiment (outside the repository). Our own adaptation - no published marker-free method was found.
Works in SCENE coordinates (bundle USD, Z up, floor z=0), same as common/vt.py, so common/cmpv.py can render before/after.
Parts copied / adapted from common/vt.py: find_planes, plane_axes (imported), cell grid, per-keyframe depth states."""
import os, sys, json, math, time
import numpy as np, cv2
from scipy import ndimage as ndi
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, vt
import open3d as o3d

CELL = 0.04          # evidence grid on the wall plane (m)
BAND = 0.04          # scan surface within this distance of the plane counts as "wall present" (drift doubles walls by a few cm)
THROUGH = 0.15       # a keyframe measured depth this far behind the plane = "saw through"
MAX_D = 4.5

def load(job):
    G = vtc.read_prims(vtc.usd_path(job)); cam = vtc.cameras(job)
    V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F)
    return dict(job=job, G=G, cam=cam, V=V, F=F, C=C, fc=c, fn=n, far=ar)

def wall_planes(S, log=lambda s: None):
    planes, th = vt.find_planes(S["fc"], S["fn"], S["far"], log)
    return [p for p in planes if p["kind"] == "wall"], planes, th

def grid(p, S, zmax=None):
    """cell grid over the whole extent of the on-plane scan faces, floor (z=0) to top. -> dict(x0, y0, nx, ny)"""
    e1, e2 = vt.plane_axes(p); c, n = S["fc"], S["fn"]
    sel = (n @ p["n"] > 0.85) & (np.abs(c @ p["n"] - p["d"]) < BAND)
    if sel.sum() < 100: return None
    x = c[sel] @ e1; ztop = float(np.percentile(S["V"][:, 2], 99.9)) if zmax is None else zmax
    x0, x1 = float(x.min()) - 0.3, float(x.max()) + 0.3
    return dict(x0=x0, y0=0.0, nx=int(math.ceil((x1 - x0) / CELL)), ny=int(math.ceil(ztop / CELL)))

def cell_points(p, g, off=0.0):
    e1, e2 = vt.plane_axes(p)
    xs, ys = g["x0"] + (np.arange(g["nx"]) + .5) * CELL, g["y0"] + (np.arange(g["ny"]) + .5) * CELL
    return (p["n"] * (p["d"] + off))[None, None] + xs[None, :, None] * e1 + ys[:, None, None] * e2      # (ny, nx, 3), row 0 = floor

def surface(p, g, scene):
    """per cell: sup (scan surface on the plane), tback (distance behind the plane of the first scan surface; inf = open), front (object in front of the wall within 0.6 m)"""
    P = cell_points(p, g, 0.10).astype(np.float32); d = np.broadcast_to((-p["n"]).astype(np.float32), P.shape)
    t, pid, buv = scene.cast(P.reshape(-1, 3), d.reshape(-1, 3)); img, hit = scene.shade(t, pid, buv)
    t = t.reshape(P.shape[:2]) - 0.10
    g["sup"] = np.abs(t) <= BAND; g["tback"] = t; g["col"] = img.reshape(P.shape)
    P2 = cell_points(p, g, 0.60).astype(np.float32); t2, _, _ = scene.cast(P2.reshape(-1, 3), d.reshape(-1, 3))
    g["front"] = t2.reshape(P.shape[:2]) < 0.60 - BAND - 0.02

def evidence(p, g, cam, depth_cache, ks, collect=None):
    """per cell counts over keyframes ks: seen (cell in view, in front of camera, not grazing) · agree (depth on the plane) · through (depth > plane + THROUGH)
    · nodepth (depth filtered out) · occ (something nearer). collect(k, idx, Xw) is called with the world points measured behind the plane."""
    Pc = cell_points(p, g).astype(np.float32); ny, nx = Pc.shape[:2]; w, h, fx, fy, cx, cy = cam["K"]; n = p["n"].astype(np.float32)
    names = ("seen", "agree", "through", "nodepth", "occ"); cnt = {k: np.zeros(ny * nx, np.int32) for k in names}; dsum = np.zeros(ny * nx, np.float64)
    st = 8; Pg = Pc[st // 2::st, st // 2::st]; lo, hi = Pc.reshape(-1, 3).min(0), Pc.reshape(-1, 3).max(0); used = 0
    for k in ks:
        Tk = cam["T"][k]; c = Tk[:3, 3].astype(np.float32); s = float(c @ n - p["d"])
        if s < 0.25 or s > MAX_D or np.any(c < lo - MAX_D) or np.any(c > hi + MAX_D): continue
        R = Tk[:3, :3].astype(np.float32); X = (Pg - c) @ R; z = X[..., 2]
        ok = (z > 0.2) & (np.abs(X[..., 0] / np.maximum(z, 1e-3) * fx + cx - w / 2) < w / 2) & (np.abs(X[..., 1] / np.maximum(z, 1e-3) * fy + cy - h / 2) < h / 2)
        if not ok.any(): continue
        jj, ii = np.nonzero(ok); j0, j1, i0, i1 = max(0, jj.min() * st - st), min(ny, (jj.max() + 2) * st), max(0, ii.min() * st - st), min(nx, (ii.max() + 2) * st)
        Xs = Pc[j0:j1, i0:i1].reshape(-1, 3) - c; dist = np.linalg.norm(Xs, axis=1); cosv = -(Xs @ n) / dist; Xc = Xs @ R; z = Xc[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"): u, v = Xc[:, 0] / z * fx + cx, Xc[:, 1] / z * fy + cy
        ok = (z > 0.2) & (dist < MAX_D) & (cosv > 0.3) & (u > 3) & (u < w - 4) & (v > 3) & (v < h - 4)
        if ok.sum() < 20: continue
        used += 1; dimg = depth_cache(k); ui, vi = np.round(u[ok]).astype(int), np.round(v[ok]).astype(int); dd = dimg[vi, ui]; zz = z[ok]; tol = 0.04 + 0.012 * zz
        sub = np.nonzero(ok)[0]; sj, si = np.divmod(sub, i1 - i0); idx = (sj + j0) * nx + (si + i0)
        cnt["seen"][idx] += 1; cnt["nodepth"][idx[dd <= 0]] += 1; cnt["agree"][idx[(dd > 0) & (np.abs(dd - zz) <= tol)]] += 1
        th = dd > zz + THROUGH; cnt["through"][idx[th]] += 1; cnt["occ"][idx[(dd > 0) & (dd < zz - tol)]] += 1
        if th.any():
            dsum[idx[th]] += (dd[th] - zz[th]) * cosv[ok][th]                       # how far behind the plane (perpendicular, approx)
            if collect is not None:
                Xw = c + (Xs[ok][th] * (dd[th] / zz[th])[:, None])                 # measured point = same ray scaled to the measured depth
                collect(k, idx[th], Xw)
    out = {k: v.reshape(ny, nx) for k, v in cnt.items()}; out["behind"] = (dsum / np.maximum(cnt["through"], 1)).reshape(ny, nx); out["frames"] = used
    return out

def up(a, s=4): return np.repeat(np.repeat(a[::-1], s, 0), s, 1)

# ───────── region proposals: places on a wall plane where the wall was expected but not measured
def proposals(p, g, ev, min_area=0.06, max_area=6.0):
    """notwall cell = watched by >= 6 keyframes, fewer than 40 % of them measured the wall, and it was not simply hidden by something in front.
    -> list of dict(mask slice, cells, area, bbox, evidence rates, enclosure, floor contact)"""
    seen = ev["seen"]; s = np.maximum(seen, 1)
    wall = g["sup"] | ((seen >= 6) & (ev["agree"] / s >= 0.5))
    hidden = (ev["occ"] / s > 0.34) | g["front"]
    notwall = (seen >= 6) & (ev["agree"] / s < 0.4) & ~hidden & ((ev["through"] + ev["nodepth"]) / s >= 0.4)
    notwall = ndi.binary_opening(ndi.binary_closing(notwall, structure=np.ones((3, 3), bool)), structure=np.ones((2, 2), bool))
    lab, k = ndi.label(notwall); out = []
    for i, sl in enumerate(ndi.find_objects(lab), 1):
        m = lab[sl] == i; area = float(m.sum() * CELL * CELL)
        if area < min_area or area > max_area: continue
        full = np.zeros(notwall.shape, bool); full[sl][m] = True
        ring = ndi.binary_dilation(full, iterations=3) & ~full
        known = ring & ~hidden & (seen >= 3); wk = wall & known
        enc = float(wk.sum() / max(known.sum(), 1)); known_frac = float(known.sum() / max(ring.sum(), 1))
        # enclosure by side: wall on the left / right / top / bottom of the box (a mirror or window sits IN a wall; the edge of a wall or a piece of furniture does not)
        j0, j1, i0, i1 = sl[0].start, sl[0].stop, sl[1].start, sl[1].stop; pad = 3
        def side(a): return float(a.mean()) if a.size else 0.0
        sides = dict(left=side(wall[j0:j1, max(0, i0 - pad):i0]), right=side(wall[j0:j1, i1:i1 + pad]), top=side(wall[j1:j1 + pad, i0:i1]), bottom=side(wall[max(0, j0 - pad):j0, i0:i1]),
                     bottom_hidden=side(hidden[max(0, j0 - pad):j0, i0:i1]))
        t, a_, n_, sn = ev["through"][sl][m], ev["agree"][sl][m], ev["nodepth"][sl][m], seen[sl][m]
        out.append(dict(mask=full, sl=sl, cells=int(m.sum()), area=round(area, 3), x=[round(g["x0"] + i0 * CELL, 2), round(g["x0"] + i1 * CELL, 2)], z=[round(j0 * CELL, 2), round(j1 * CELL, 2)],
                        box_fill=round(float(m.mean()), 2), enclosed=round(enc, 2), ring_known=round(known_frac, 2), sides={k_: round(v, 2) for k_, v in sides.items()},
                        seen_med=float(np.median(sn)), agree_rate=round(float(a_.sum() / sn.sum()), 3), through_rate=round(float(t.sum() / sn.sum()), 3), nodepth_rate=round(float(n_.sum() / sn.sum()), 3),
                        through_cells=round(float((t >= 2).mean()), 2), reaches_floor=bool(j0 * CELL < 0.30)))
    return out

def mirror_scores(p, g, cam, depth_cache, ks, regs, scene_front, scene_all, fn_all):
    """test (c) for all proposals of one plane: is what the keyframes measured BEHIND the plane the mirror image of real geometry IN FRONT of it?
    point test: reflect each measured point across the plane -> distance to the scan in front.
    ray test: follow the camera ray to the plane, bounce it, hit the scan -> predicted range; compare with the measured range (tolerance 10 cm + 3 %).
    A surface perpendicular to the plane (floor, ceiling, side wall) looks the same mirrored or continued, so those hits are counted separately as 'ambiguous';
    'informative' = the bounced ray lands on a surface that is NOT perpendicular to the plane."""
    n = p["n"].astype(np.float32); lab = np.zeros(g["sup"].size, np.int32)
    for i, r in enumerate(regs, 1): lab[r["mask"].ravel()] = i
    pts = []
    def collect(k, idx, Xw):
        m = lab[idx] > 0
        if m.any(): pts.append((np.full(int(m.sum()), k), idx[m], Xw[m]))
    evidence(p, g, cam, depth_cache, ks, collect)
    for r in regs: r["score"] = dict(points=0, frames=0)
    if not pts: return
    K = np.concatenate([a for a, _, _ in pts]); I = np.concatenate([b for _, b, _ in pts]); X = np.concatenate([c for _, _, c in pts]).astype(np.float32)
    off = X @ n - p["d"]; Xr = X - 2 * off[:, None] * n
    dm = scene_front.sc.compute_distance(o3d.core.Tensor(Xr)).numpy()
    Pc = cell_points(p, g).reshape(-1, 3).astype(np.float32); H = Pc[I]; C = cam["T"][K][:, :3, 3].astype(np.float32)
    r_ = H - C; L = np.linalg.norm(r_, axis=1); r_ /= L[:, None]; meas = np.linalg.norm(X - C, axis=1)
    rr = r_ - 2 * (r_ @ n)[:, None] * n
    t, pid, _ = scene_all.cast((H + 0.03 * n).astype(np.float32), rr.astype(np.float32)); hit = np.isfinite(t)
    res = np.where(hit, meas - (L + t + 0.03), np.nan); good = hit & (np.abs(res) < 0.10 + 0.03 * meas)
    perp = np.zeros(len(X), bool); perp[hit] = np.abs(fn_all[pid[hit]] @ n) < 0.3
    for i, r in enumerate(regs, 1):
        m = lab[I] == i
        if not m.any(): continue
        inf = m & hit & ~perp
        r["score"] = dict(points=int(m.sum()), frames=int(len(np.unique(K[m]))), behind_med_m=round(float(np.median(-off[m])), 2),
                          point_in6=round(float((dm[m] < 0.06).mean()), 3), point_in10=round(float((dm[m] < 0.10).mean()), 3), point_med_cm=round(100 * float(np.median(dm[m])), 1),
                          ray_agree=round(float(good[m].mean()), 3), ray_res_med_cm=round(100 * float(np.nanmedian(res[m])), 1) if hit[m].any() else None,
                          ray_res_mad_cm=round(100 * float(np.nanmedian(np.abs(res[m] - np.nanmedian(res[m])))), 1) if hit[m].any() else None,
                          ambiguous_share=round(float((m & hit & perp).sum() / max((m & hit).sum(), 1)), 2), informative_points=int(inf.sum()),
                          informative_agree=round(float(good[inf].mean()), 3) if inf.sum() >= 30 else None)
        r["_K"] = np.unique(K[m]); r["_obs"] = (K[m], I[m])

def _ncc(a, b):
    a = a - a.mean(0); b = b - b.mean(0); den = math.sqrt(float((a * a).sum() * (b * b).sum()))
    return float((a * b).sum() / den) if den > 1e-9 else 0.0

def photo_scores(p, g, cam, depth_cache, color_cache, ks, regs, scene_all, max_frames=80):
    """test (d), needs no depth: under the mirror hypothesis the PHOTO inside the region must look like the room seen by bouncing the camera rays off the plane.
    Per keyframe: colours seen at the region's cells vs colours of the scan where the bounced rays land -> zero-mean correlation over RGB (ignores brightness / tint).
    Control: the same with the region flipped left-right (what a chance match of smooth shading gives). Frames whose predicted picture is flat (no structure) are skipped."""
    Pc = cell_points(p, g).reshape(-1, 3).astype(np.float32); w, h, fx, fy, cx, cy = cam["K"]; n = p["n"].astype(np.float32)
    for r in regs:
        idx = np.nonzero(r["mask"].ravel())[0]; H = Pc[idx]; jj, ii = np.divmod(idx, g["nx"])
        flip = (jj * g["nx"] + (ii.min() + ii.max() - ii))                     # same row, mirrored column inside the box
        pos = {int(c): q for q, c in enumerate(idx)}; fl = np.array([pos.get(int(c), -1) for c in flip])
        cand = []
        for k in ks:
            Tk = cam["T"][k]; c = Tk[:3, 3].astype(np.float32); s = float(c @ n - p["d"])
            if s < 0.25 or s > MAX_D: continue
            Xs = H - c; dist = np.linalg.norm(Xs, axis=1); cosv = -(Xs @ n) / dist; Xc = Xs @ Tk[:3, :3].astype(np.float32); z = Xc[:, 2]
            with np.errstate(divide="ignore", invalid="ignore"): u, v = Xc[:, 0] / z * fx + cx, Xc[:, 1] / z * fy + cy
            ok = (z > 0.2) & (dist < MAX_D) & (cosv > 0.3) & (u > 3) & (u < w - 4) & (v > 3) & (v < h - 4)
            if ok.mean() < 0.6: continue
            cand.append((k, ok, u, v, z, Xs / dist[:, None], float(np.median(cosv))))
        if len(cand) > max_frames: cand = [cand[i] for i in np.round(np.linspace(0, len(cand) - 1, max_frames)).astype(int)]
        nccs, ctl, wts, front = [], [], [], []
        for k, ok, u, v, z, rdir, cosm in cand:
            dimg = depth_cache(k); ui, vi = np.clip(np.round(u).astype(int), 0, w - 1), np.clip(np.round(v).astype(int), 0, h - 1); dd = dimg[vi, ui]
            ok = ok & ~((dd > 0) & (dd < z - (0.04 + 0.012 * z)))                # not hidden by something in front
            rr = rdir - 2 * (rdir @ n)[:, None] * n
            t, pid, buv = scene_all.cast((H + 0.03 * n).astype(np.float32), rr.astype(np.float32)); img, hit = scene_all.shade(t, pid, buv); ok &= hit
            if ok.sum() < max(30, 0.5 * len(idx)): continue
            obs = color_cache(k)[vi, ui].astype(np.float32) / 255.0; pred = img
            if pred[ok].std(0).mean() < 0.03 or obs[ok].std(0).mean() < 0.02: continue      # flat picture: says nothing
            nccs.append(_ncc(obs[ok], pred[ok])); wts.append(int(ok.sum())); front.append(cosm)
            ok2 = ok & (fl >= 0) & ok[np.clip(fl, 0, None)]
            ctl.append(_ncc(obs[ok2], pred[np.clip(fl, 0, None)][ok2]) if ok2.sum() >= 30 else 0.0)
        r["photo"] = dict(frames_tried=len(cand), frames=len(nccs), ncc_med=round(float(np.median(nccs)), 3) if nccs else None, ncc_p25=round(float(np.percentile(nccs, 25)), 3) if nccs else None,
                          control_med=round(float(np.median(ctl)), 3) if ctl else None, frontal_frames=int(sum(1 for f in front if f > 0.7)),
                          ncc_frontal_med=round(float(np.median([a for a, f in zip(nccs, front) if f > 0.7])), 3) if any(f > 0.7 for f in front) else None)

# ───────── decision (our own rule; thresholds chosen on the LAB capture and checked on the CORRIDOR capture)
RULE = dict(area=(0.10, 4.0), box_fill=0.6, enclosed=0.7, ring_known=0.5, side=0.5, points=200, frames=5, ray_agree=0.6, photo_frames=5, ncc=0.45)
def judge(r):
    """-> (label, tests dict). mirror only if every test passes. 'glass' = enclosed opening that keyframes saw through but whose depth is NOT a mirror image (window) - left alone."""
    s, ph, sd = r["score"], r.get("photo", {}), r["sides"]
    t = dict(a_size=RULE["area"][0] <= r["area"] <= RULE["area"][1] and r["box_fill"] >= RULE["box_fill"],
             b_enclosed=r["enclosed"] >= RULE["enclosed"] and r["ring_known"] >= RULE["ring_known"] and min(sd["left"], sd["right"], sd["top"]) >= RULE["side"] and (sd["bottom"] >= RULE["side"] or sd["bottom_hidden"] >= 0.5),
             b_off_floor=not r["reaches_floor"],
             c_depth_enough=s.get("points", 0) >= RULE["points"] and s.get("frames", 0) >= RULE["frames"],
             c_depth_mirror=s.get("ray_agree", 0) >= RULE["ray_agree"],
             d_photo_mirror=(ph.get("frames") or 0) >= RULE["photo_frames"] and (ph.get("ncc_med") or 0) >= RULE["ncc"])
    if all(t.values()): lab = "mirror"
    elif t["a_size"] and t["b_enclosed"] and t["b_off_floor"] and t["c_depth_enough"] and not t["c_depth_mirror"]: lab = "glass"
    else: lab = "none"
    return lab, t
