"""(B) step 2: pick frames and project photos onto the UV atlas with Open3D project_images_to_albedo.
python proj_B.py <job> <B_dir> <name> [frames=200] [tex=4096] [img=1920] [poses=<npy, N x4x4 map frame>] [sel=<json list of keyframes>]"""
import sys, os, json, time, numpy as np, cv2, open3d as o3d
import txu; import s2c
job, bdir, name = sys.argv[1:4]; kw = dict(a.split("=", 1) for a in sys.argv[4:]); NF, TEX, IMG = int(kw.get("frames", 200)), int(kw.get("tex", 4096)), int(kw.get("img", 1920))
out = os.path.join(bdir, name); os.makedirs(out, exist_ok=True); T = {}; t_all = time.time()
t0 = time.time(); d = s2c.load(job); P = np.load(kw["poses"]) if "poses" in kw else d["P_fix"]; z = np.load(os.path.join(bdir, "mesh_uv.npz")); V, F, uv, C, Nn = z["V"], z["F"], z["uv"], z["C"], z["N"]; T["load"] = time.time() - t0
t0 = time.time()
if "sel" in kw: ks = json.load(open(kw["sel"]))
else:
    allowed = ~txu.excluded(len(P)) if job.rstrip("/") == s2c.LAB else np.ones(len(P), bool)
    ks = txu.select_frames(d, d["P_fix"], V, Nn, NF, allowed)
json.dump(ks, open(os.path.join(out, "frames.json"), "w")); T["select"] = time.time() - t0
t0 = time.time(); fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks]); ks = [k for k in ks if int(d["row"][k]) in fr]; T["read_video"] = time.time() - t0
t0 = time.time(); s = IMG / 1920.0; imgs, Ks, Es = [], [], []
for k in ks:
    im = fr[int(d["row"][k])]
    if IMG != 1920: im = cv2.resize(im, (IMG, IMG * 3 // 4), interpolation=cv2.INTER_AREA)
    fx, fy, cx, cy = d["Kfull"][k]; imgs.append(o3d.t.geometry.Image(np.ascontiguousarray(im)))
    Ks.append(o3d.core.Tensor(np.array([[fx * s, 0, cx * s], [0, fy * s, cy * s], [0, 0, 1]]), o3d.core.float64)); Es.append(o3d.core.Tensor(np.linalg.inv(P[k]), o3d.core.float64))
del fr
tm = o3d.t.geometry.TriangleMesh(); tm.vertex["positions"] = o3d.core.Tensor(V); tm.triangle["indices"] = o3d.core.Tensor(F); tm.vertex["normals"] = o3d.core.Tensor(Nn); tm.vertex["colors"] = o3d.core.Tensor(C)
tm.triangle["texture_uvs"] = o3d.core.Tensor(uv); T["prep"] = time.time() - t0
t0 = time.time(); alb = tm.project_images_to_albedo(imgs, Ks, Es, tex_size=TEX, update_material=False).as_tensor().numpy(); T["project"] = time.time() - t0
t0 = time.time(); base = tm.bake_vertex_attr_textures(TEX, {"colors"}, margin=2.0, fill=0.0)["colors"].numpy()      # fallback: vertex colours where no photo landed
base8 = (np.clip(base, 0, 1) * 255).astype(np.uint8); alb = alb[:, :, :3]; empty = (alb.max(2) == 0); inside = base.max(2) > 0
tex = np.where(empty[..., None], base8, alb)
# which way is v ? test on triangle centroids against vertex colours
cu = uv.mean(1); cc = C[F].mean(1); i = np.random.default_rng(0).permutation(len(F))[:20000]
x = np.clip((cu[i, 0] * TEX).astype(int), 0, TEX - 1); e = [float(np.abs(base[np.clip((yy * TEX).astype(int), 0, TEX - 1), x] - cc[i]).mean()) for yy in (cu[i, 1], 1 - cu[i, 1])]
v_down = e[0] < e[1]                                              # True: image row = v*size  -> flip so that the saved picture has v = 1 at the top (USD / GL rule)
if v_down: tex = tex[::-1]; empty = empty[::-1]; inside = inside[::-1]
cv2.imwrite(os.path.join(out, "albedo.jpg"), np.ascontiguousarray(tex[:, :, ::-1]), [cv2.IMWRITE_JPEG_QUALITY, 90]); T["finish"] = time.time() - t0
res = dict(name=name, frames=len(ks), tex=TEX, img=IMG, v_down_in_open3d=bool(v_down), flip_test=e, photo_texel_pct=round(100 * float((~empty & inside).sum() / max(inside.sum(), 1)), 1),
           tex_bytes=os.path.getsize(os.path.join(out, "albedo.jpg")), seconds={k: round(v, 1) for k, v in T.items()}, total_s=round(time.time() - t_all, 1), peak_mb=txu.peak_mb())
json.dump(res, open(os.path.join(out, "proj.json"), "w"), indent=1); print(json.dumps(res))
