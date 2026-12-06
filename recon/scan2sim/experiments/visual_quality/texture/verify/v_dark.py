"""verifier: does Open3D project_images_to_albedo darken texels that only some of the photos see? (same test as devB3.py, nothing written outside verify)"""
import sys, os, json, time, numpy as np, cv2, open3d as o3d
sys.dont_write_bytecode = True; TEX = "<SCRATCH>/vt2/texture"; sys.path.insert(0, TEX)
import txu; import s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]; z = np.load(TEX + "/B_lab/mesh_uv.npz"); V, F, uv = z["V"], z["F"], z["uv"]
ks = json.load(open(TEX + "/B_lab/t4k_f200/frames.json"))[::5][:12]; fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks])
tm = o3d.t.geometry.TriangleMesh(); tm.vertex["positions"] = o3d.core.Tensor(V); tm.triangle["indices"] = o3d.core.Tensor(F); tm.triangle["texture_uvs"] = o3d.core.Tensor(uv)
def mk(k):
    im = cv2.resize(fr[int(d["row"][k])], (960, 720), interpolation=cv2.INTER_AREA); fx, fy, cx, cy = d["Kfull"][k] * .5
    return (o3d.t.geometry.Image(np.ascontiguousarray(im)), o3d.core.Tensor(np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), o3d.core.float64), o3d.core.Tensor(np.linalg.inv(P[k]), o3d.core.float64)), float(im.mean())
def run(L): return tm.project_images_to_albedo([x[0] for x in L], [x[1] for x in L], [x[2] for x in L], tex_size=2048, update_material=False).as_tensor().numpy().astype(np.float32)[:, :, :3]
t0 = time.time(); M = [mk(k) for k in ks]; L = [m[0] for m in M]; single = [run([x]) for x in L]; allv = run(L); print("seconds", round(time.time() - t0), "photo mean", round(float(np.mean([m[1] for m in M])), 1))
cnt = sum((s.max(2) > 0).astype(int) for s in single); mean_vis = sum(single) / np.maximum(cnt, 1)[..., None]
for c in range(1, 7):
    m = cnt == c
    if m.sum() < 100: continue
    print(f"texels seen by {c} of 12 photos: {100 * m.mean():.1f}% of the texture ; brightness with all 12 = {allv[m].mean():.1f} ; mean of the photos that see it = {mean_vis[m].mean():.1f} ; ratio {allv[m].mean() / max(mean_vis[m].mean(), 1e-6):.2f}")
lit = cnt > 0; print("mean brightness of lit texels: 1 photo", round(float(single[0][single[0].max(2) > 0].mean()), 1), "| 4 photos", round(float((lambda a: a[a.max(2) > 0].mean())(run(L[:4]))), 1), "| 12 photos", round(float(allv[allv.max(2) > 0].mean()), 1))
