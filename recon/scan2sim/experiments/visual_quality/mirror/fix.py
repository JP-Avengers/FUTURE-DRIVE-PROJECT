"""Mirror handling + backdrop (experiment outside the repository; the mirror rule is OUR OWN adaptation, not a published method).
python fix.py <job> <out dir> [--step N]
out dir gets the same files common/cmpv.py reads: backdrop.npz · visual_drop.npy · sheet_000.npz/.jpg (one per mirror) · result.json · mesh_fixed.ply (map frame, phantom faces removed)"""
import os, sys, json, math, time, csv
import numpy as np, cv2, open3d as o3d
from scipy import ndimage as ndi
import mir, detect, vtc, vt
OFF = 0.010; TS = 0.002; PAD = 1          # patch 1 cm in front of the wall · 2 mm texels · patch = box + 1 cell (4 cm) so the photo brings its own mirror edge

def sharpness(cam):
    od = np.array([[float(x) for x in r[:13]] for r in list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]])
    q = od[:, 5:9]; dq = np.abs((q[1:] * q[:-1]).sum(1)).clip(0, 1); dt = np.maximum(np.diff(od[:, 0]), 1e-4)
    ang = np.r_[2 * np.arccos(dq) / dt, 0]; lin = np.r_[np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / dt, 0]; r = cam["row"]
    return (1.0 / (1.0 + (ang[r] / 0.35) ** 2 + (lin[r] / 1.2) ** 2)).clip(0.15, 1), od[r, 9:13]

def patch_box(r):
    g = r["g"]; sl = r["sl"]; j0, j1, i0, i1 = max(0, sl[0].start - PAD), min(g["ny"], sl[0].stop + PAD), max(0, sl[1].start - PAD), min(g["nx"], sl[1].stop + PAD)
    tb = g["tback"]; ring = np.zeros(tb.shape, bool); ring[max(0, j0 - 4):j1 + 4, max(0, i0 - 4):i1 + 4] = True; ring[j0:j1, i0:i1] = False
    t = tb[ring & g["sup"] & (np.abs(tb) < 0.12)]; back = float(np.median(t)) if len(t) >= 20 else 0.0         # the wall around the region sits this far behind the nominal plane
    return dict(j0=j0, j1=j1, i0=i0, i1=i1, x0=g["x0"] + i0 * mir.CELL, x1=g["x0"] + i1 * mir.CELL, z0=g["y0"] + j0 * mir.CELL, z1=g["y0"] + j1 * mir.CELL, d=float(r["p"]["d"] - back), wall_back_cm=round(100 * back, 1), ring=ring)

def choose_photo(r, b, cam, depth_cache, sharp, Kf, top=6):
    """ONE photo for the patch: whole patch in view, nothing in front, sharp, close and frontal - but NOT so frontal that the person holding the phone is in the mirror
    (the camera sees itself where its perpendicular foot on the wall falls inside the patch; we ask for the foot to be >= 0.25 m outside)."""
    p = r["p"]; n = p["n"]; e1, e2 = vt.plane_axes(p); w, h, fx, fy, cx, cy = cam["K"]
    xs, zs = np.meshgrid(np.linspace(b["x0"], b["x1"], 12), np.linspace(b["z0"], b["z1"], 16)); P = (n * b["d"])[None] + xs.reshape(-1, 1) * e1 + zs.reshape(-1, 1) * e2
    out = []
    for k in range(len(cam["ids"])):
        T = cam["T"][k]; c = T[:3, 3]; s = float(c @ n - b["d"])
        if s < 0.4 or s > 3.5: continue
        X = (P - c) @ T[:3, :3]; z = X[:, 2]
        if (z < 0.2).any(): continue
        u, v = X[:, 0] / z * fx + cx, X[:, 1] / z * fy + cy
        if (u < 8).any() or (u > w - 9).any() or (v < 8).any() or (v > h - 9).any(): continue
        dd = depth_cache(k)[np.round(v).astype(int), np.round(u).astype(int)]; occ = float(((dd > 0) & (dd < z - (0.05 + 0.012 * z))).mean())
        if occ > 0.02: continue
        dist = np.linalg.norm(P - c, axis=1); cosv = float(np.median(s / dist)); fxf = Kf[k][0]
        res = float(np.median(dist)) / fxf / max(cosv, 1e-3)                      # metres of wall per photo pixel
        fx_, fz_ = float(c @ e1), float(c @ e2); self_d = max(b["x0"] - fx_, fx_ - b["x1"], b["z0"] - fz_, fz_ - b["z1"])    # > 0: foot outside the patch
        q = float(sharp[k]) * min(1.0, TS / res) ** 0.5 * (0.4 + 0.6 * cosv) * (1.0 if self_d >= 0.25 else 0.3)
        out.append(dict(k=k, q=round(q, 3), cos=round(cosv, 2), dist_m=round(float(np.median(dist)), 2), mm_per_px=round(1000 * res, 2), sharp=round(float(sharp[k]), 2), self_outside_m=round(self_d, 2)))
    out.sort(key=lambda a: -a["q"]); return out[:top], len(out)

def bake(r, b, cam, k, photo, Kf):
    """flat texture of the patch from photo k (plane homography). row 0 = top."""
    p = r["p"]; n = p["n"]; e1, e2 = vt.plane_axes(p); W, H = int(round((b["x1"] - b["x0"]) / TS)), int(round((b["z1"] - b["z0"]) / TS))
    o = n * b["d"] + e1 * b["x0"] + e2 * b["z1"]; A = np.stack([e1 * TS, -e2 * TS, o + e1 * TS / 2 - e2 * TS / 2], 1)
    T = cam["T"][k]; fx, fy, cx, cy = Kf[k]; Km = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    Hm = Km @ T[:3, :3].T @ (A - np.c_[np.zeros(3), np.zeros(3), T[:3, 3]])
    return cv2.warpPerspective(photo, Hm, (W, H), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

def refine_box(r, b, cam, k, photo, Kf, out_png=None, M=0.12, EDGE=0.03):
    """the 4 cm evidence grid only gives the outline to +-4 cm. The photo shows the real edge: flatten the photo around the box (12 cm margin) and, for each side,
    take the OUTERMOST long straight edge within 10 cm outside .. 6 cm inside of the grid outline (outermost, because stripes reflected inside a mirror are edges too).
    -> new box = that outline + 3 cm so the texture carries the mirror's own edge. Sides with no clear edge keep the grid outline + one cell."""
    g = r["g"]; sl = r["sl"]; raw = dict(x0=g["x0"] + sl[1].start * mir.CELL, x1=g["x0"] + sl[1].stop * mir.CELL, z0=g["y0"] + sl[0].start * mir.CELL, z1=g["y0"] + sl[0].stop * mir.CELL)
    wide = dict(b); wide.update(x0=raw["x0"] - M, x1=raw["x1"] + M, z0=raw["z0"] - M, z1=raw["z1"] + M); tex = bake(r, wide, cam, k, photo, Kf); H, W = tex.shape[:2]
    gray = cv2.GaussianBlur(cv2.cvtColor(tex, cv2.COLOR_RGB2GRAY).astype(np.float32), (0, 0), 2.0); m = int(round(M / TS))
    gx = np.abs(cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)) / 8; gy = np.abs(cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)) / 8
    ih, iw = H - 2 * m, W - 2 * m; px = np.median(gx[m + ih // 10:H - m - ih // 10], 0); py = np.median(gy[:, m + iw // 10:W - m - iw // 10], 1)
    out_, in_ = int(round(0.10 / TS)), int(round(0.06 / TS)); info = {}
    def pick(prof, pos, sign):                                   # sign -1: outside is towards smaller index
        lo, hi = (pos - out_, pos + in_) if sign < 0 else (pos - in_, pos + out_); lo, hi = max(lo, 2), min(hi, len(prof) - 3); w_ = prof[lo:hi + 1]
        if w_.max() < 2.0: return None, float(w_.max())
        idx = np.nonzero(w_ >= 0.5 * w_.max())[0]; return lo + int(idx[0] if sign < 0 else idx[-1]), float(w_.max())
    L, sL = pick(px, m, -1); R, sR = pick(px, W - m, +1); T_, sT = pick(py, m, -1); B_, sB = pick(py, H - m, +1)
    nb = dict(b); pad1 = mir.CELL
    nb["x0"] = wide["x0"] + L * TS - EDGE if L is not None else raw["x0"] - pad1; nb["x1"] = wide["x0"] + R * TS + EDGE if R is not None else raw["x1"] + pad1
    nb["z1"] = wide["z1"] - T_ * TS + EDGE if T_ is not None else raw["z1"] + pad1; nb["z0"] = wide["z1"] - B_ * TS - EDGE if B_ is not None else raw["z0"] - pad1
    info = dict(grid_box=[round(raw[k_], 3) for k_ in ("x0", "x1", "z0", "z1")], photo_box=[round(nb[k_], 3) for k_ in ("x0", "x1", "z0", "z1")], edge_strength=dict(left=round(sL, 1), right=round(sR, 1), top=round(sT, 1), bottom=round(sB, 1)),
                found=dict(left=L is not None, right=R is not None, top=T_ is not None, bottom=B_ is not None), mirror_size_m=[round(nb["x1"] - nb["x0"] - 2 * EDGE, 3), round(nb["z1"] - nb["z0"] - 2 * EDGE, 3)])
    if out_png:
        dbg = tex.copy(); cv2.rectangle(dbg, (m, m), (W - m, H - m), (255, 255, 0), 1)
        cv2.rectangle(dbg, (int((nb["x0"] - wide["x0"]) / TS), int((wide["z1"] - nb["z1"]) / TS)), (int((nb["x1"] - wide["x0"]) / TS), int((wide["z1"] - nb["z0"]) / TS)), (255, 0, 0), 1); cv2.imwrite(out_png, dbg[:, :, ::-1])
    return nb, info

def match_wall_colour(tex, r, b):
    """the photo and the scan colours differ in exposure: scale the texture so its wall border has the colour of the scan wall right outside the patch"""
    g = r["g"]; ring = b["ring"] & g["sup"]
    if ring.sum() < 20: return tex, [1, 1, 1]
    ref = np.median(vtc.srgb2lin(g["col"][ring]), 0); m = max(3, int(round(0.010 / TS))); t = vtc.srgb2lin(tex.astype(np.float32) / 255)
    border = np.ones(t.shape[:2], bool); border[m:-m, m:-m] = False; cur = np.median(t[border], 0); gain = np.clip(ref / np.maximum(cur, 1e-3), 0.6, 1.6)
    return (np.clip(vtc.lin2srgb(t * gain), 0, 1) * 255).astype(np.uint8), [round(float(x), 2) for x in gain]

def phantom_faces(S, r, b, cam, depth_cache, ks):
    """faces to remove: (A) everything on / behind the wall inside the patch outline, (B) geometry behind the wall that keyframes could only have measured THROUGH the patch
    (kept if at least 2 keyframes measured it along a ray that does not pass through the patch = it is real, seen from somewhere else)."""
    p = r["p"]; n = p["n"].astype(np.float32); e1, e2 = vt.plane_axes(p); c_ = S["fc"]; off = c_ @ n - b["d"]; x, z = c_ @ e1, c_[:, 2]
    inside = (x > b["x0"]) & (x < b["x1"]) & (z > b["z0"]) & (z < b["z1"]); rim = 0.012
    A = (x > b["x0"] + rim) & (x < b["x1"] - rim) & (z > b["z0"] + rim) & (z < b["z1"] - rim) & (off < 0.025) | (inside & (off > OFF - 0.003) & (off < 0.025))
    cand = np.nonzero((off < -0.06) & (np.abs(x - (b["x0"] + b["x1"]) / 2) < 6) & ~A)[0]; X = c_[cand]; w, h, fx, fy, cx, cy = cam["K"]
    thr = np.zeros(len(cand), np.int32); oth = np.zeros(len(cand), np.int32); geo = np.zeros(len(cand), bool)
    for k in ks:
        T = cam["T"][k]; c = T[:3, 3].astype(np.float32); s = float(c @ n - b["d"])
        if s < 0.05: continue                                    # only cameras in front of the wall can look through the mirror
        Xc = (X - c) @ T[:3, :3].astype(np.float32); zz = Xc[:, 2]; ok = zz > 0.2
        u, v = Xc[:, 0] / np.maximum(zz, 1e-3) * fx + cx, Xc[:, 1] / np.maximum(zz, 1e-3) * fy + cy; ok &= (u > 1) & (u < w - 2) & (v > 1) & (v < h - 2)
        if not ok.any(): continue
        i = np.nonzero(ok)[0]; lam = s / (s - off[cand[i]]); Hh = c + (X[i] - c) * lam[:, None]; hx, hz = Hh @ e1, Hh[:, 2]
        through = (hx > b["x0"]) & (hx < b["x1"]) & (hz > b["z0"]) & (hz < b["z1"]); geo[i[through]] = True
        dd = depth_cache(k)[np.round(v[i]).astype(int), np.round(u[i]).astype(int)]; agree = (dd > 0) & (np.abs(dd - zz[i]) < 0.05 + 0.012 * zz[i])
        thr[i[through & agree]] += 1; oth[i[~through & agree]] += 1
    B = np.zeros(len(c_), bool); B[cand[geo & (oth < 2)]] = True
    return A, B, dict(on_wall_faces=int(A.sum()), on_wall_m2=round(float(S["far"][A].sum()), 3), behind_faces=int(B.sum()), behind_m2=round(float(S["far"][B].sum()), 3),
                      behind_candidates_seen_through=int(geo.sum()), kept_because_seen_from_elsewhere=int((geo & (oth >= 2)).sum()), behind_with_depth_support=int((geo & (thr >= 1)).sum()))

def run(job, out, step=1, log=lambda s: print(s, flush=True)):
    os.makedirs(out, exist_ok=True); t0 = time.time(); S, walls, regs = detect.run(job, step, log); cam = S["cam"]; res = dict(job=job, proposals=len(regs), rule=mir.RULE, regions=[])
    for r in regs:
        r["label"], r["tests"] = mir.judge(r)
        res["regions"].append({k: v for k, v in r.items() if k not in ("mask", "sl", "p", "g", "_K", "_obs")})
    mirrors = [r for r in regs if r["label"] == "mirror"]; res["mirrors"] = len(mirrors); res["glass"] = sum(r["label"] == "glass" for r in regs)
    log(f"   proposals {len(regs)} -> mirrors {len(mirrors)} · glass {res['glass']}  ({time.time() - t0:.0f} s)")
    _, planes, _ = mir.wall_planes(S); bd = vt.backdrop(S["G"], planes, lambda s: None); np.savez(os.path.join(out, "backdrop.npz"), v=bd[0], f=bd[1], c=bd[2])
    dc = {}
    def depth_cache(k):
        if k not in dc: dc[k] = vtc.read_depth(cam["depth"][k])
        return dc[k]
    drop = np.zeros(len(S["F"]), bool); res["fixes"] = []
    if mirrors: sharp, Kf = sharpness(cam)
    for mi, r in enumerate(mirrors):
        b = patch_box(r); top, ncand = choose_photo(r, b, cam, depth_cache, sharp, Kf); fixd = dict(wall=r["wall"], x=[round(b["x0"], 2), round(b["x1"], 2)], z=[round(b["z0"], 2), round(b["z1"], 2)], wall_back_cm=b["wall_back_cm"], photo_candidates=ncand, photo_top=top)
        p = r["p"]; n = p["n"]; e1, e2 = vt.plane_axes(p)
        if top:
            k = top[0]["k"]; photo = vt.read_frames(cam["video"], [cam["row"][k]])[int(cam["row"][k])]
            b, rinfo = refine_box(r, b, cam, k, photo, Kf, os.path.join(out, f"refine_{mi:03d}.png")); fixd.update(refine=rinfo, x=[round(b["x0"], 3), round(b["x1"], 3)], z=[round(b["z0"], 3), round(b["z1"], 3)])
        A, B, info = phantom_faces(S, r, b, cam, depth_cache, range(0, len(cam["ids"]), 2)); drop |= A | B; fixd.update(removed=info)
        if top:
            tex = bake(r, b, cam, k, photo, Kf); tex, gain = match_wall_colour(tex, r, b); fixd.update(photo=k, gain=gain, texture="photo")
        else:                                                    # no usable photo: neutral colour of the wall around it
            ring = b["ring"] & r["g"]["sup"]; col = np.median(r["g"]["col"][ring], 0) if ring.any() else np.array([.7, .7, .7]); tex = np.full((16, 16, 3), (col * 255).astype(np.uint8), np.uint8); fixd.update(texture="neutral")
        xy = np.array([[b["x0"], b["z0"]], [b["x1"], b["z0"]], [b["x1"], b["z1"]], [b["x0"], b["z1"]]]); v = (n * (b["d"] + OFF))[None] + xy[:, :1] * e1 + xy[:, 1:] * e2
        uv = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.float32)
        np.savez(os.path.join(out, f"sheet_{mi:03d}.npz"), v=v.astype(np.float32), f=np.array([[0, 1, 2], [0, 2, 3]]), uv=uv); cv2.imwrite(os.path.join(out, f"sheet_{mi:03d}.jpg"), tex[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])
        res["fixes"].append(fixd); log(f"   mirror {mi}: {json.dumps(fixd)}")
    np.save(os.path.join(out, "visual_drop.npy"), drop); res["faces_removed"] = int(drop.sum()); res["seconds"] = round(time.time() - t0, 1)
    # the same removal on the engine's raw mesh (map frame; same vertices and faces as the bundle's Visual) for the shared metrics
    m = o3d.io.read_triangle_mesh(os.path.join(job, "build", "mesh_raw.ply")); F = np.asarray(m.triangles)
    if len(F) == len(drop):
        m.triangles = o3d.utility.Vector3iVector(F[~drop]); m.remove_unreferenced_vertices(); o3d.io.write_triangle_mesh(os.path.join(out, "mesh_fixed.ply"), m); res["mesh_fixed"] = os.path.join(out, "mesh_fixed.ply")
    json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    return res

if __name__ == "__main__":
    step = int(sys.argv[sys.argv.index("--step") + 1]) if "--step" in sys.argv else 1
    r = run(sys.argv[1], sys.argv[2], step)
    print(json.dumps({k: v for k, v in r.items() if k not in ("regions",)}, indent=1, default=str))
