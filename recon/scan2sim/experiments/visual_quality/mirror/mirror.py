"""Mirror handling + backdrop for unseen areas (experiment, outside the repository).
The mirror detector is OUR OWN adaptation (no published marker-free method was found):
  for every wall plane, regions where keyframes measured depth clearly BEHIND the wall are tested with
  (a) wall not confirmed there (no depth / behind) and >= 300 depth points measured behind it       (b) enclosed by wall and not reaching the floor
  (c1) geometry: points measured behind the plane, reflected across it, land on real surfaces in front
  (c2) photo: what the photo shows inside the region equals the real (coloured) room along the REFLECTED ray
mirror = a & b & c1 & c2  ->  phantom faces behind the plane are dropped, a flat patch with ONE frontal photo is put on the wall.
Everything else is left as it is; a backdrop (boundary walls + ceiling cap, vt.backdrop) sits behind all remaining holes.
Output folder is in the format of common/cmpv.py (backdrop.npz, visual_drop.npy, sheet_*.npz/jpg) + regions.json + debug pictures.
python mirror.py <job> <out> [--step N]
"""
import os, sys, json, time, math, pickle
import numpy as np, cv2
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
import mir, photo_sym
from mir import vt, vtc, CELL
SHIFTS = np.round(np.arange(-0.50, 0.501, 0.02), 3)
TH = dict(min_area=0.05, min_thr=3, unconfirmed=0.5, enclosed=0.7, below=0.5, floor=0.15, sym=0.55, max_shift=0.08, min_pts=300, ncc=0.80, min_views=3, min_std=0.03)
TEXEL = 0.002; PATCH_OFF = 0.012; UNDER_OFF = 0.004; SNAP_PAD = 0.15

def unconfirmed(ch, scale=1.0, holes=False):
    """cells where keyframes looked at the wall but did NOT measure it there: mostly 'no depth' or 'behind' (a mirror is mostly 'no depth':
    in the LAB 59 % no depth, 13 % behind, 22 % on the wall). Not where something stands in front. holes=True also takes never-measured holes of the mesh"""
    ag, thr, frt, nod = [ndi.uniform_filter(a.astype(np.float32), 3) for a in ch["cnt"]]; seen = ag + thr + nod; rho = ag / np.maximum(seen, 1e-3)
    c = (seen >= 4 * scale) & (rho < 0.5)
    if holes: c |= (seen < 4 * scale) & ~ch["sup"]
    return ch["mine"] & c & (frt < 0.5 * (seen + frt) + 1e-3) & (frt < np.maximum(seen, 2 * scale))

def propose(ch, scale=1.0):
    """candidate regions: wall not confirmed (see unconfirmed) or seen through by >= 3 keyframes -> [(region, through-seed)]"""
    ag, thr, frt, nod = ch["cnt"]; mt = max(2, int(round(TH["min_thr"] * scale)))
    seed = (thr >= mt) & (thr > ag) & ch["mine"]
    m = ndi.binary_closing(seed | unconfirmed(ch, scale), structure=np.ones((3, 3), bool), iterations=2)
    m = ndi.binary_fill_holes(ndi.binary_opening(m, structure=np.ones((5, 5), bool)))
    lab, k = ndi.label(m)
    return [(lab == i, seed) for i in range(1, k + 1) if (lab == i).sum() * CELL * CELL >= TH["min_area"]]

def grow(ch, r, scale=1.0):
    """region -> plus the never-measured mesh holes touching it, limited to 30 cm around it"""
    win = ndi.binary_dilation(r, iterations=15); cand = (unconfirmed(ch, scale, holes=True) & win) | r
    cand = ndi.binary_opening(ndi.binary_fill_holes(ndi.binary_closing(cand, structure=np.ones((3, 3), bool), iterations=2)), structure=np.ones((5, 5), bool)) | r
    lab, k = ndi.label(cand); ids = np.unique(lab[r]); return np.isin(lab, ids[ids > 0])

def local_plane(p, ch, r):
    """the wall right around the region (mesh surface in a ring) -> plane (n, d); falls back to the Manhattan plane"""
    ring = ndi.binary_dilation(r, iterations=10) & ~ndi.binary_dilation(r, iterations=2) & np.isfinite(ch["tback"]) & (np.abs(ch["tback"]) < 0.12)
    if ring.sum() < 80: return p["n"].copy(), float(p["d"]), dict(refit=False)
    jj, ii = np.nonzero(ring); x = ch["x0"] + (ii + .5) * CELL; y = ch["y0"] + (jj + .5) * CELL; t = ch["tback"][ring].astype(np.float64)
    A = np.c_[x, y, np.ones(len(x))]; keep = np.ones(len(x), bool)
    for it in range(4):
        co = np.linalg.lstsq(A[keep], t[keep], rcond=None)[0]; res = t - A @ co; keep = np.abs(res - np.median(res[keep])) < 0.02
        if keep.sum() < 60: return p["n"].copy(), float(p["d"]), dict(refit=False)
    a, b, c = co
    if math.hypot(a, b) > 0.08: return p["n"].copy(), float(p["d"]), dict(refit=False, tilt=round(math.hypot(a, b), 3))
    e1, e2 = vt.plane_axes(p); n = p["n"] + a * e1 + b * e2; s = np.linalg.norm(n)
    return n / s, float((p["d"] - c) / s), dict(refit=True, tilt_cm_per_m=round(100 * math.hypot(a, b), 1), offset_cm=round(-100 * float(np.median(t[keep])), 1), ring_cells=int(keep.sum()))

def geo_sym(Xb, n, d, tree):
    """(c1) reflect the points measured behind the plane -> share landing on real surface in front; 'invariant' = points that would also agree
    if the mirror plane were 20-50 cm elsewhere (surfaces perpendicular to the mirror: floor, ceiling, side wall) = no evidence about the plane position"""
    off = Xb @ n - d; A = []
    for s in SHIFTS:
        dist, _ = tree.query(Xb - 2 * (off - s)[:, None] * n[None], k=1, distance_upper_bound=0.3, workers=-1); A.append(dist < 0.05 + 0.015 * np.abs(off))
    A = np.array(A); cur = A.mean(1); near = np.abs(SHIFTS) <= TH["max_shift"] + 1e-6; ib = np.nonzero(near)[0][np.argmax(cur[near])]
    inv = A[np.abs(SHIFTS) >= 0.2].mean(0) >= 0.5; nd = int((~inv).sum())
    return dict(sym=round(float(cur[ib]), 2), sym_shift=float(SHIFTS[ib]), sym_at0=round(float(cur[len(SHIFTS) // 2]), 2), sym_null=round(float(np.median(cur[np.abs(SHIFTS) >= 0.2])), 2),
                invariant_frac=round(float(inv.mean()), 2), diag_pts=nd, sym_diag=round(float(A[ib][~inv].mean()), 2) if nd else None, curve_m20_p20=[round(float(x), 2) for x in cur[15:36:2]])

def score_region(p, ch, r0, seed, cam, dcache, vids, V, scene, scale, out, rid):
    ag, thr, frt, nod = ch["cnt"]; mt = max(2, int(round(TH["min_thr"] * scale)))
    r = grow(ch, r0, scale); ny, nx = r.shape; jj, ii = np.nonzero(r); area = float(r.sum() * CELL * CELL)
    x0, x1, y0, y1 = ch["x0"] + ii.min() * CELL, ch["x0"] + (ii.max() + 1) * CELL, ch["y0"] + jj.min() * CELL, ch["y0"] + (jj.max() + 1) * CELL
    wall = (ch["sup"] | ((ag >= mt) & (ag > thr + nod))) & ~r
    # ring cells hidden by something standing in front (sink, box) say nothing about the wall -> left out; a side with nothing left = None (unknown)
    hidden = ~wall & (frt >= np.maximum(ag + thr + nod, 2 * scale))
    ring0 = ndi.binary_dilation(r, iterations=6) & ~ndi.binary_dilation(r, iterations=1); ring = ring0 & ~hidden
    enc = float(wall[ring].mean()) if ring.sum() >= max(10, 0.3 * ring0.sum()) else 0.0
    def side(sl):
        m = np.zeros_like(r); m[sl] = True; m &= ring; return round(float(wall[m].mean()), 2) if m.sum() >= 10 else None
    sides = dict(below=side((slice(0, jj.min()), slice(ii.min(), ii.max() + 1))), above=side((slice(jj.max() + 1, ny), slice(ii.min(), ii.max() + 1))),
                 left=side((slice(jj.min(), jj.max() + 1), slice(0, ii.min()))), right=side((slice(jj.min(), jj.max() + 1), slice(ii.max() + 1, nx))))
    n, d, pl = local_plane(p, ch, r)
    cnt, pts, perk = mir.observe(p, ch, cam, vids, dcache, cells=np.nonzero(r.ravel())[0], collect=True)
    c4 = [int(cnt[i][r].sum()) for i in range(4)]
    res = dict(id=rid, wall=ch["id"], wall_n=np.round(p["n"], 2).tolist(), wall_d=round(float(p["d"]), 2), area_m2=round(area, 3), seed_area_m2=round(float(r0.sum() * CELL * CELL), 3),
               w_m=round(float(x1 - x0), 2), h_m=round(float(y1 - y0), 2), x=[round(float(x0), 3), round(float(x1), 3)], z=[round(float(y0), 3), round(float(y1), 3)],
               rect_fill=round(float(r.sum() / ((ii.max() - ii.min() + 1) * (jj.max() - jj.min() + 1))), 2), bbox_cells=[int(ii.min()), int(jj.min()), int(ii.max()), int(jj.max())],
               unconfirmed_frac=round(float((unconfirmed(ch, scale, holes=True) | seed)[r].mean()), 2), through_frac=round(float(seed[r].mean()), 2), mesh_hole_frac=round(float((~ch["sup"])[r].mean()), 2), real_surface_within_60cm=round(float((ch["tback"][r] < 0.6).mean()), 2),
               obs=dict(on_wall=c4[0], behind=c4[1], in_front=c4[2], no_depth=c4[3], keyframes=len(perk), keyframes_through=int(sum(1 for q in perk if q[2] >= 20))),
               enclosed=round(enc, 2), enclosed_sides=sides, ring_hidden_frac=round(float(hidden[ring0].mean()), 2) if ring0.any() else None, reaches_floor=bool(y0 < TH["floor"]), local_plane=pl)
    Xb = pts[:, 2:5]; res["behind_pts"] = int(len(Xb)); g = None
    if len(Xb) >= TH["min_pts"]:
        off = Xb @ n - d; res["behind_m_p10_50_90"] = [round(float(x), 2) for x in np.percentile(-off, [10, 50, 90])]
        sel = np.random.default_rng(0).permutation(len(Xb))[:8000]; tree = cKDTree(V[(V @ n - d) > 0.03][::2]); g = geo_sym(Xb[sel], n, d, tree)
    res["geo"] = g
    ph = photo_sym.photo_test(scene, cam, p, ch, r, perk, n, d, dbg=os.path.join(out, f"photo_{rid:02d}.png"), min_std=TH["min_std"]); det = ph.pop("detail")
    ph["views_detail"] = [dict(k=s["k"], ncc=s.get("ncc"), ncc_through=s.get("ncc_through")) for s in det]; res["photo"] = ph
    a = area >= TH["min_area"] and res["unconfirmed_frac"] >= TH["unconfirmed"] and len(Xb) >= TH["min_pts"]
    b = enc >= TH["enclosed"] and not res["reaches_floor"] and (sides["below"] is None or sides["below"] >= TH["below"])
    c1 = g is not None and g["sym"] >= TH["sym"]
    c2 = ph["ncc_median"] is not None and ph["scored"] >= TH["min_views"] and ph["ncc_median"] >= TH["ncc"]
    res["tests"] = dict(a_wall_unconfirmed_and_seen_behind=bool(a), b_enclosed_not_floor=bool(b), c1_geometry_mirrored=bool(c1), c2_photo_mirrored=bool(c2))
    recess = res["real_surface_within_60cm"] > 0.5 and not (c1 and c2)
    res["cls"] = "mirror" if (a and b and c1 and c2) else ("recess" if recess else ("opening_or_glass" if (a and b) else "edge_or_doorway"))
    return res, r, pts, perk, (n, d)

# ───────── repair
def rect_corners(p, xr, zr, n, d, off=0.0, pad=0.0):
    """rectangle of the region (wall coordinates) put on the local plane -> 4 corners (bottom-left, bottom-right, top-right, top-left seen from the room... in e1/e2 order)"""
    e1, e2 = vt.plane_axes(p); out = []
    for xx, yy in ((xr[0] - pad, zr[0] - pad), (xr[1] + pad, zr[0] - pad), (xr[1] + pad, zr[1] + pad), (xr[0] - pad, zr[1] + pad)):
        X = p["n"] * p["d"] + e1 * xx + e2 * yy; X = X + p["n"] * ((d - X @ n) / (p["n"] @ n)); out.append(X + n * off)
    return np.array(out)

def pick_photo(cam, C, n, perk):
    """ONE photo: sees the whole rectangle with margin, nothing in front, most frontal / sharp / close"""
    best = None; cen = C.mean(0)
    for q in perk:
        k = int(q[0]); T = cam["T"][k]; fx, fy, cx, cy = cam["Kf"][k]; Xc = (C - T[:3, 3]) @ T[:3, :3]
        if (Xc[:, 2] < 0.3).any(): continue
        u, v = Xc[:, 0] / Xc[:, 2] * fx + cx, Xc[:, 1] / Xc[:, 2] * fy + cy
        if u.min() < 60 or u.max() > 1920 - 60 or v.min() < 60 or v.max() > 1440 - 60: continue
        if q[4] > 0.05 * q[1]: continue                                  # something in front of it in this view
        dv = T[:3, 3] - cen; dist = np.linalg.norm(dv); cosv = float(dv @ n) / dist
        if cosv < 0.5: continue
        res_m = dist / fx / cosv; s = min(1.0, TEXEL / res_m) ** 0.5 * (0.3 + 0.7 * cosv) * float(cam["sharp"][k])
        if best is None or s > best[0]: best = (s, k, dist, cosv)
    return best

def make_patch(cam, C, k, photo, wall_rgb):
    """flat quad + texture (row 0 = top). photo None -> neutral wall colour"""
    w_m, h_m = np.linalg.norm(C[1] - C[0]), np.linalg.norm(C[3] - C[0]); W, H = int(round(w_m / TEXEL)), int(round(h_m / TEXEL))
    if photo is None: tex = np.tile(np.asarray(wall_rgb, np.uint8)[None, None], (H, W, 1))
    else:
        T = cam["T"][k]; fx, fy, cx, cy = cam["Kf"][k]; Xc = (C - T[:3, 3]) @ T[:3, :3]; uv = np.c_[Xc[:, 0] / Xc[:, 2] * fx + cx, Xc[:, 1] / Xc[:, 2] * fy + cy].astype(np.float32)
        dst = np.float32([[0, H], [W, H], [W, 0], [0, 0]]) - 0.5
        M = cv2.getPerspectiveTransform(dst, uv); tex = cv2.warpPerspective(photo, M, (W, H), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
    v = C.astype(np.float32); f = np.array([[0, 1, 2], [0, 2, 3]]); uvs = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    return v, f, uvs, tex

def snap_rect(cam, p, res, n, d, k, photo, dbg=None):
    """the evidence rectangle is a blur of many passes (drift of several cm). The patch shows ONE photo, so its sides are moved (at most 12 cm) onto the
    straight edges of the mirror in THAT photo: photo flattened onto the wall, a side = the line where an edge runs along all three thirds of its length"""
    xr, zr = list(res["x"]), list(res["z"]); C = rect_corners(p, xr, zr, n, d, 0.0, SNAP_PAD); v, f, uv, tex = make_patch(cam, C, k, photo, None)
    g = cv2.GaussianBlur(cv2.cvtColor(tex, cv2.COLOR_RGB2GRAY).astype(np.float32) / 255, (0, 0), 1.5); H, W = g.shape
    gx = cv2.dilate(np.abs(cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)), np.ones((1, 5), np.uint8)); gy = cv2.dilate(np.abs(cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)), np.ones((5, 1), np.uint8))
    px = lambda m: int(round(m / TEXEL)); pad = px(SNAP_PAD); L, R, T_, B = pad, W - pad, pad, H - pad; rng = px(0.12); info = {}
    def line(G_, pos, lo, hi, axis):
        a, b = lo + int(0.1 * (hi - lo)), hi - int(0.1 * (hi - lo)); th = np.array_split(np.arange(a, b), 3)
        return min(float(np.median(G_[t, pos] if axis == 0 else G_[pos, t])) for t in th)
    def best(G_, pos0, lo, hi, axis, lim):
        c = [(line(G_, q, lo, hi, axis), q) for q in range(max(3, pos0 - rng), min(lim - 3, pos0 + rng) + 1)]; s_, q = max(c); return (q, s_) if s_ >= 0.02 else (pos0, s_)
    for it in range(2):
        (L2, sl), (R2, sr) = best(gx, L, T_, B, 0, W), best(gx, R, T_, B, 0, W); (T2, st), (B2, sb) = best(gy, T_, L2, R2, 1, H), best(gy, B, L2, R2, 1, H)
        if it == 0: L, R, T_, B, rng = L2, R2, T2, B2, px(0.02)
    info = dict(moved_cm=dict(left=round((L2 - pad) * TEXEL * 100, 1), right=round((R2 - (W - pad)) * TEXEL * 100, 1), top=round(-(T2 - pad) * TEXEL * 100, 1), bottom=round(-(B2 - (H - pad)) * TEXEL * 100, 1)),
                edge_strength=dict(left=round(sl, 3), right=round(sr, 3), top=round(st, 3), bottom=round(sb, 3)), found=dict(left=bool(sl >= 0.02), right=bool(sr >= 0.02), top=bool(st >= 0.02), bottom=bool(sb >= 0.02)))
    xn = [xr[0] - SNAP_PAD + L2 * TEXEL, xr[0] - SNAP_PAD + R2 * TEXEL]; zn = [zr[1] + SNAP_PAD - B2 * TEXEL, zr[1] + SNAP_PAD - T2 * TEXEL]
    if dbg:
        im = np.ascontiguousarray(tex[:, :, ::-1]); cv2.rectangle(im, (pad, pad), (W - pad, H - pad), (0, 0, 255), 1); cv2.rectangle(im, (L2, T2), (R2, B2), (0, 255, 0), 1); cv2.imwrite(dbg, im)
    return xn, zn, info

def phantom_faces(G, p, ch, res, n, d, cam, pts, pad=0.03):
    """Visual faces to drop: (1) behind the plane and, from a keyframe that measured through the region, seen THROUGH the rectangle; (2) on the plane inside the rectangle (the patch replaces them)"""
    V, F, _ = G["Visual"]; c = (V[F[:, 0]] + V[F[:, 1]] + V[F[:, 2]]) / 3; off = c @ n - d; e1, e2 = vt.plane_axes(p)
    ux, uz = res["union_x"], res["union_z"]
    def inside(X, pad_): return (X @ e1 > ux[0] - pad_) & (X @ e1 < ux[1] + pad_) & (X @ e2 > uz[0] - pad_) & (X @ e2 < uz[1] + pad_)
    beh = np.nonzero((off < -0.03) & (off > -8.0))[0]; hit = np.zeros(len(beh), bool); ks = np.unique(pts[:, 1]).astype(int)
    for k in ks:
        cc = cam["T"][k][:3, 3]; s = float(cc @ n - d)
        if s < 0.1: continue
        X = cc[None] + (c[beh] - cc[None]) * (s / (s - off[beh]))[:, None]; hit |= inside(X, pad)
    on = np.nonzero((np.abs(off) < 0.04) & inside(c, 0.02))[0]
    drop = np.zeros(len(F), bool); drop[beh[hit]] = True; drop[on] = True
    a, b, cc_ = V[F[beh[hit], 0]], V[F[beh[hit], 1]], V[F[beh[hit], 2]]; ar = float(np.linalg.norm(np.cross(b - a, cc_ - a), axis=1).sum() / 2)
    return drop, dict(phantom_faces=int(hit.sum()), phantom_area_m2=round(ar, 2), phantom_depth_behind_m=[round(float(x), 2) for x in np.percentile(-off[beh[hit]], [10, 50, 90])] if hit.any() else None,
                      on_plane_faces_replaced=int(len(on)), keyframes_through=int(len(ks)))

def underlay(p, ch, res, wall_rgb, pad=0.06, margin=12):
    """wall-colour texture for the union area + pad: colours of the scan surface around it, spread inwards (so the patch has no visible border)"""
    ux, uz = res["union_x"], res["union_z"]; ny, nx = ch["sup"].shape
    i0, i1 = int(np.clip(math.floor((ux[0] - pad - ch["x0"]) / CELL), 0, nx - 1)), int(np.clip(math.ceil((ux[1] + pad - ch["x0"]) / CELL), 1, nx))
    j0, j1 = int(np.clip(math.floor((uz[0] - pad - ch["y0"]) / CELL), 0, ny - 1)), int(np.clip(math.ceil((uz[1] + pad - ch["y0"]) / CELL), 1, ny))
    a0, a1, b0, b1 = max(0, i0 - margin), min(nx, i1 + margin), max(0, j0 - margin), min(ny, j1 + margin)
    ref = ch["ref"][b0:b1, a0:a1].astype(np.float32); known = ch["sup"][b0:b1, a0:a1].copy()
    k0, k1, l0, l1 = int(math.floor((ux[0] - 0.04 - ch["x0"]) / CELL)) - a0, int(math.ceil((ux[1] + 0.04 - ch["x0"]) / CELL)) - a0, int(math.floor((uz[0] - 0.04 - ch["y0"]) / CELL)) - b0, int(math.ceil((uz[1] + 0.04 - ch["y0"]) / CELL)) - b0
    known[max(0, l0):max(0, l1), max(0, k0):max(0, k1)] = False
    rect = (slice(j0 - b0, j1 - b0), slice(i0 - a0, i1 - a0)); xr, zr = [ch["x0"] + i0 * CELL, ch["x0"] + i1 * CELL], [ch["y0"] + j0 * CELL, ch["y0"] + j1 * CELL]
    if known.sum() < 30: return (xr, zr), np.tile(np.asarray(wall_rgb, np.uint8)[None, None], (8, 8, 1))
    fill = np.zeros_like(ref); done = np.zeros(known.shape, bool)
    for sg in (2.0, 5.0, 12.0, 30.0):
        e_, den = vt.nblur(ref, known, sg); new = ~done & (den > 0.03); fill[new] = e_[new]; done |= new
    fill[~done] = vtc.srgb2lin(np.asarray(wall_rgb, np.float32) / 255)
    t = (np.clip(vtc.lin2srgb(fill[rect][::-1]), 0, 1) * 255 + .5).astype(np.uint8)
    return (xr, zr), cv2.resize(t, (t.shape[1] * 4, t.shape[0] * 4), interpolation=cv2.INTER_CUBIC)

def repair(G, cam, keep, out, log=print):
    F = G["Visual"][1]
    for f_ in os.listdir(out):
        if f_.startswith("sheet_"): os.remove(os.path.join(out, f_))
    # repair
    drop = np.zeros(len(F), bool); sheets = 0; mirrors = [k for k in keep if k[5]["cls"] == "mirror"]
    need = {}
    for p, ch, r, pts, perk, res, (n, d) in mirrors:
        Cq = rect_corners(p, res["x"], res["z"], n, d, PATCH_OFF, SNAP_PAD); best = pick_photo(cam, Cq, n, perk)
        if best is None: Cq = rect_corners(p, res["x"], res["z"], n, d, PATCH_OFF); best = pick_photo(cam, Cq, n, perk); res["no_room_to_snap"] = True
        res["patch_photo"] = None if best is None else dict(keyframe=int(best[1]), dist_m=round(float(best[2]), 2), cos=round(float(best[3]), 2))
        if best is not None: need[res["id"]] = int(best[1])
    fr = vt.read_frames(cam["video"], [cam["row"][k] for k in need.values()]) if need else {}
    for p, ch, r, pts, perk, res, (n, d) in mirrors:
        k = need.get(res["id"]); photo = fr.get(int(cam["row"][k])) if k is not None else None; xr, zr = list(res["x"]), list(res["z"])
        if photo is not None and not res.get("no_room_to_snap"):
            xr, zr, res["snap"] = snap_rect(cam, p, res, n, d, k, photo, os.path.join(out, f"snap_{res['id']:02d}.png"))
        res["rect_x"], res["rect_z"] = [round(float(x), 3) for x in xr], [round(float(x), 3) for x in zr]
        res["union_x"] = [min(xr[0], res["x"][0]), max(xr[1], res["x"][1])]; res["union_z"] = [min(zr[0], res["z"][0]), max(zr[1], res["z"][1])]
        ringc = ndi.binary_dilation(r, iterations=8) & ~ndi.binary_dilation(r, iterations=3) & ch["sup"]
        wall_rgb = (np.clip(vtc.lin2srgb(np.median(ch["ref"][ringc], 0)), 0, 1) * 255).astype(np.uint8) if ringc.any() else np.array([200, 200, 200], np.uint8)
        # underlay: the wall's own colour (spread in from the scan surface around it) under the whole evidence area - covers what is left of the hole and
        # of the reflection-coloured scan surface; then the mirror itself on top
        (ux, uz), tex_u = underlay(p, ch, res, wall_rgb); Cu = rect_corners(p, ux, uz, n, d, UNDER_OFF); Cq = rect_corners(p, xr, zr, n, d, PATCH_OFF)
        for Cc, ph_, tx in ((Cu, None, tex_u), (Cq, photo, None)):
            v, f, uv, tex = make_patch(cam, Cc, k, ph_, wall_rgb)
            if tx is not None: tex = tx
            cv2.imwrite(os.path.join(out, f"sheet_{sheets:03d}.jpg"), tex[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95]); np.savez(os.path.join(out, f"sheet_{sheets:03d}.npz"), v=v, f=f, uv=uv); sheets += 1
        dr, info = phantom_faces(G, p, ch, res, n, d, cam, pts); drop |= dr
        res["repair"] = dict(info, patch="one photo" if photo is not None else "neutral wall colour", patch_m=[round(float(xr[1] - xr[0]), 2), round(float(zr[1] - zr[0]), 2)], wall_rgb=wall_rgb.tolist())
        res["rect_corners_scene"] = np.round(Cq, 4).tolist(); res["plane_n"] = np.round(n, 5).tolist(); res["plane_d"] = round(d, 4)
        log(f"   mirror #{res['id']}: {res['repair']}  photo {res['patch_photo']}  snap {res.get('snap')}")
    np.save(os.path.join(out, "visual_drop.npy"), drop); return drop

def run(job, out, step=1, log=print):
    t0 = time.time(); G, cam, dcache, planes, (c, n_, ar), scene, work = mir.evidence(job, out, step, log)
    V, F, C = G["Visual"]; vids = list(range(0, len(cam["ids"]), step)); regs = []; keep = []; t1 = time.time()
    for p, ch in work:
        rr = []
        for r0, seed in propose(ch, 1.0 / step):
            res, r, pts, perk, pl = score_region(p, ch, r0, seed, cam, dcache, vids, V, scene, 1.0 / step, out, len(regs))
            regs.append(res); rr.append(res); keep.append((p, ch, r, pts, perk, res, pl))
            g, ph = res["geo"] or {}, res["photo"]
            log(f"#{res['id']:2d} {res['cls']:16s} wall {res['wall']} {res['area_m2']:.2f} m2 ({res['w_m']:.2f}x{res['h_m']:.2f} z {res['z'][0]:.2f}-{res['z'][1]:.2f}) unconf {res['unconfirmed_frac']:.2f} thr {res['through_frac']:.2f} behind-pts {res['behind_pts']} enc {res['enclosed']:.2f} below {res['enclosed_sides']['below']} floor {int(res['reaches_floor'])}"
                f" | geo sym {g.get('sym')} inv {g.get('invariant_frac')} diag {g.get('sym_diag')} (n {g.get('diag_pts')}) | photo ncc {ph['ncc_median']} ({ph['scored']} views) ctrl {ph['ncc_through_median']} | {res['tests']}")
        mir.debug_png(p, ch, os.path.join(out, f"ev_{ch['id']}.png"), rr)
    t2 = time.time()
    drop = repair(G, cam, keep, out, log)
    bd = vt.backdrop(G, planes, log); np.savez(os.path.join(out, "backdrop.npz"), v=bd[0], f=bd[1], c=bd[2])
    summ = dict(job=job, keyframes=len(vids), walls=len(work), regions=len(regs), classes={c_: int(sum(1 for r in regs if r["cls"] == c_)) for c_ in sorted(set(r["cls"] for r in regs))},
                mirrors=[r["id"] for r in regs if r["cls"] == "mirror"], visual_faces_dropped=int(drop.sum()), thresholds=TH,
                seconds=dict(evidence=round(t1 - t0, 1), regions=round(t2 - t1, 1), repair_backdrop=round(time.time() - t2, 1), total=round(time.time() - t0, 1)))
    json.dump(dict(summary=summ, regions=regs), open(os.path.join(out, "regions.json"), "w"), indent=1)
    for p, ch in work: ch.pop("own", None)
    pickle.dump(dict(keep=keep, planes=planes, summary=summ), open(os.path.join(out, "det.pkl"), "wb"))
    return summ

def repair_only(job, out, log=print):
    """redo the repair from the saved detection (fast)"""
    D = pickle.load(open(os.path.join(out, "det.pkl"), "rb")); G, cam, dcache = mir.setup(job, log); keep = D["keep"]
    for f_ in os.listdir(out):
        if f_.startswith("sheet_"): os.remove(os.path.join(out, f_))
    drop = repair(G, cam, keep, out, log); summ = D["summary"]; summ["visual_faces_dropped"] = int(drop.sum())
    json.dump(dict(summary=summ, regions=[k[5] for k in keep]), open(os.path.join(out, "regions.json"), "w"), indent=1)
    pickle.dump(D, open(os.path.join(out, "det.pkl"), "wb")); return summ

if __name__ == "__main__":
    job, out = sys.argv[1:3]; step = int(sys.argv[sys.argv.index("--step") + 1]) if "--step" in sys.argv else 1
    print(json.dumps(repair_only(job, out) if "--repair-only" in sys.argv else run(job, out, step), indent=1))
