"""(B2) Open3D UV atlas + our own photo projection (because Open3D 0.19 project_images_to_albedo darkens every texel that only some photos see).
For every texel of the atlas: 3-D position and normal are baked with Open3D; every chosen photo that sees the texel (not hidden: depth rendered from the mesh;
not on a depth edge; phone depth agrees with the mesh) votes with weight^POW, weight = sharpness x facing x resolution x distance from the photo border.
python proj_B2.py <job> <B_dir> <name> [frames=200] [tex=4096] [poses=<npy>] [sel=<json>] [pow=8] [gain=1]"""
import sys, os, json, time, numpy as np, cv2, open3d as o3d
import txu; import s2c
job, bdir, name = sys.argv[1:4]; kw = dict(a.split("=", 1) for a in sys.argv[4:]); NF, TEX, POW, GAIN = int(kw.get("frames", 200)), int(kw.get("tex", 4096)), float(kw.get("pow", 8)), int(kw.get("gain", 1))
out = os.path.join(bdir, name); os.makedirs(out, exist_ok=True); T = {}; t_all = time.time()
t0 = time.time(); d = s2c.load(job); P = np.load(kw["poses"]) if "poses" in kw else d["P_fix"]; z = np.load(os.path.join(bdir, "mesh_uv.npz")); V, F, uv, C, Nn = z["V"], z["F"], z["uv"], z["C"], z["N"]; T["load"] = time.time() - t0
t0 = time.time()
if "sel" in kw: ks = json.load(open(kw["sel"]))
else: ks = txu.select_frames(d, d["P_fix"], V, Nn, NF, ~txu.excluded(len(P)) if job.rstrip("/") == s2c.LAB else np.ones(len(P), bool))
json.dump(ks, open(os.path.join(out, "frames.json"), "w")); sharp = txu.sharpness(d); T["select"] = time.time() - t0
t0 = time.time(); fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks]); ks = [k for k in ks if int(d["row"][k]) in fr]; T["read_video"] = time.time() - t0
t0 = time.time(); tm = o3d.t.geometry.TriangleMesh(); tm.vertex["positions"] = o3d.core.Tensor(V); tm.triangle["indices"] = o3d.core.Tensor(F); tm.vertex["normals"] = o3d.core.Tensor(Nn); tm.vertex["colors"] = o3d.core.Tensor(C)
tm.triangle["texture_uvs"] = o3d.core.Tensor(uv); bk = tm.bake_vertex_attr_textures(TEX, {"positions", "normals", "colors"}, margin=2.0, fill=0.0)
pos, nor, base = bk["positions"].numpy(), bk["normals"].numpy(), bk["colors"].numpy(); valid = np.abs(nor).sum(2) > 0; ti = np.nonzero(valid.ravel())[0]
X = pos.reshape(-1, 3)[ti].astype(np.float32); Nt = nor.reshape(-1, 3)[ti].astype(np.float32); Nt /= np.maximum(np.linalg.norm(Nt, axis=1, keepdims=True), 1e-6); B = base.reshape(-1, 3)[ti].astype(np.float32); del pos, nor
rs = o3d.t.geometry.RaycastingScene(); rs.add_triangles(o3d.core.Tensor(V), o3d.core.Tensor(F.astype(np.uint32))); T["bake"] = time.time() - t0
t0 = time.time(); acc = np.zeros((len(ti), 3), np.float32); wsum = np.zeros(len(ti), np.float32); wbest = np.zeros(len(ti), np.float32); nseen = np.zeros(len(ti), np.uint16)
w_, h_, fxs, fys, cxs, cys = d["K"]; RW, RH = 960, 720
for k in ks:
    im = fr[int(d["row"][k])]; fx, fy, cx, cy = d["Kfull"][k]; R, t = P[k][:3, :3].astype(np.float32), P[k][:3, 3].astype(np.float32)
    Xc = (X - t) @ R; zc = Xc[:, 2]; i = np.nonzero((zc > 0.25) & (zc < 5.0))[0]; u = Xc[i, 0] / zc[i] * fx + cx; v = Xc[i, 1] / zc[i] * fy + cy
    m = (u > 8) & (u < 1911) & (v > 8) & (v < 1431); i, u, v = i[m], u[m], v[m]; zi = zc[i]
    if len(i) < 500: continue
    # hidden ? depth of the mesh seen from this camera (480x360) ; no votes on depth edges
    Kr = np.array([[fx * RW / 1920, 0, (cx + .5) * RW / 1920 - .5], [0, fy * RH / 1440, (cy + .5) * RH / 1440 - .5], [0, 0, 1]])
    uu, vv = np.meshgrid(np.arange(RW), np.arange(RH)); dc = np.stack([(uu - Kr[0, 2]) / Kr[0, 0], (vv - Kr[1, 2]) / Kr[1, 1], np.ones(uu.shape)], -1).astype(np.float32)   # z = 1 -> t_hit is the depth
    rays = np.concatenate([np.broadcast_to(t, dc.shape), dc @ R.T], -1).astype(np.float32); zr = rs.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy(); zr[~np.isfinite(zr)] = 0
    zmax, zmin = cv2.dilate(zr, np.ones((9, 9), np.uint8)), cv2.erode(zr, np.ones((9, 9), np.uint8)); edge = ((zmax - zmin) > 0.06 * np.maximum(zr, 0.3)) | (zmin <= 0)
    ur, vr = np.clip(np.round((u + .5) * RW / 1920 - .5).astype(int), 0, RW - 1), np.clip(np.round((v + .5) * RH / 1440 - .5).astype(int), 0, RH - 1)
    dirv = t - X[i]; dist = np.linalg.norm(dirv, axis=1); cosv = (dirv * Nt[i]).sum(1) / np.maximum(dist, 1e-6); slack = 1.0 / np.maximum(cosv, 0.3)     # slanted surface: depth changes fast inside one pixel
    m = (cosv > 0.2) & (np.abs(zr[vr, ur] - zi) < (0.02 + 0.01 * zi) * slack) & ~edge[vr, ur]; i, u, v, zi, cosv, slack = i[m], u[m], v[m], zi[m], cosv[m], slack[m]
    # the phone's own depth must agree with the mesh here (else this photo's pose is off against the fused surface)
    ds = cv2.imread(d["fr"]["depth"][k], cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000
    # decided per region, not per texel (a per-texel test flickers where the disagreement sits near the limit and leaves comb patterns)
    zs = cv2.resize(zr, (w_, h_), interpolation=cv2.INTER_NEAREST); bad = ((ds > 0) & (zs > 0) & (np.abs(ds - zs) > 0.04 + 0.01 * zs)).astype(np.float32); nod = (ds <= 0).astype(np.float32)
    badm = cv2.dilate((cv2.blur(bad, (9, 9)) > 0.3).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0; nodm = cv2.blur(nod, (9, 9))
    us, vs = np.clip(np.round(u * w_ / 1920).astype(int), 0, w_ - 1), np.clip(np.round(v * h_ / 1440).astype(int), 0, h_ - 1)
    m = ~badm[vs, us]; conf = (1.0 - 0.6 * nodm[vs, us][m]).astype(np.float32); i, u, v, zi, cosv = i[m], u[m], v[m], zi[m], cosv[m]
    if len(i) < 500: continue
    x0, y0 = np.floor(u).astype(np.int32), np.floor(v).astype(np.int32); ax, ay = (u - x0).astype(np.float32)[:, None], (v - y0).astype(np.float32)[:, None]
    col = ((im[y0, x0] * (1 - ax) + im[y0, x0 + 1] * ax) * (1 - ay) + (im[y0 + 1, x0] * (1 - ax) + im[y0 + 1, x0 + 1] * ax) * ay).astype(np.float32) / 255
    if GAIN:                                                    # exposure: match this photo to the mesh colours it lands on (one gain per channel)
        g = np.clip(np.median(B[i], 0) / np.maximum(np.median(col, 0), 1e-3), 0.75, 1.35); col = np.clip(col * g, 0, 1)
    border = np.minimum(np.minimum(u, 1919 - u) / 960, np.minimum(v, 1439 - v) / 720).clip(0, 1)
    w = sharp[k] * conf * cosv * np.minimum(1.0, (1.2 / np.maximum(zi, 0.3))) ** 2 * (0.15 + 0.85 * np.minimum(border * 4, 1.0)); wp = w ** POW
    acc[i] += col * wp[:, None]; wsum[i] += wp; wbest[i] = np.maximum(wbest[i], w); nseen[i] += 1
del fr; T["project"] = time.time() - t0
t0 = time.time(); seen = wsum > 0; colr = np.where(seen[:, None], acc / np.maximum(wsum, 1e-30)[:, None], B)
tex = np.zeros((TEX * TEX, 3), np.uint8); tex[ti] = (np.clip(colr, 0, 1) * 255).astype(np.uint8); tex = tex.reshape(TEX, TEX, 3)
# Open3D atlas: v = 1 at row 0 already (checked: bake of vertex colours matches with y = (1-v)*size)
cv2.imwrite(os.path.join(out, "albedo.jpg"), np.ascontiguousarray(tex[:, :, ::-1]), [cv2.IMWRITE_JPEG_QUALITY, 90]); T["finish"] = time.time() - t0
res = dict(name=name, frames=len(ks), tex=TEX, pow=POW, gain=GAIN, texels=int(len(ti)), photo_texel_pct=round(100 * float(seen.mean()), 1), photos_per_seen_texel=round(float(nseen[seen].mean()), 1),
           tex_bytes=os.path.getsize(os.path.join(out, "albedo.jpg")), seconds={k: round(v, 1) for k, v in T.items()}, total_s=round(time.time() - t_all, 1), peak_mb=txu.peak_mb())
json.dump(res, open(os.path.join(out, "proj.json"), "w"), indent=1); print(json.dumps(res))
