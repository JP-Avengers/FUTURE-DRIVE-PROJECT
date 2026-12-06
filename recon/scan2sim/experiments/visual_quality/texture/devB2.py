import sys, os, json, time, numpy as np, cv2, open3d as o3d
import txu; import s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]; z = np.load("B_lab/mesh_uv.npz"); V, F, uv, C, Nn = z["V"], z["F"], z["uv"], z["C"], z["N"]
ks = json.load(open("B_lab/t4k_f200/frames.json"))[::5][:40]; fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks])
def run(n, sc, img, tex):
    tm = o3d.t.geometry.TriangleMesh(); tm.vertex["positions"] = o3d.core.Tensor(V * sc); tm.triangle["indices"] = o3d.core.Tensor(F); tm.triangle["texture_uvs"] = o3d.core.Tensor(uv); L = []
    for k in ks[:n]:
        s = img / 1920; im = cv2.resize(fr[int(d["row"][k])], (img, img * 3 // 4), interpolation=cv2.INTER_AREA); fx, fy, cx, cy = d["Kfull"][k] * s; Pk = P[k].copy(); Pk[:3, 3] *= sc
        L.append((o3d.t.geometry.Image(np.ascontiguousarray(im)), o3d.core.Tensor(np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), o3d.core.float64), o3d.core.Tensor(np.linalg.inv(Pk), o3d.core.float64)))
    t0 = time.time(); a = tm.project_images_to_albedo([x[0] for x in L], [x[1] for x in L], [x[2] for x in L], tex_size=tex, update_material=False).as_tensor().numpy()
    nz = a.max(2) > 0; print(f"n={n} scale={sc} img={img} tex={tex}: nonzero {100 * nz.mean():.1f}% mean {a[nz].mean():.1f} p50 {np.median(a[nz]):.0f} time {time.time() - t0:.1f}s", flush=True); return a
for sc in (1.0, 0.2, 0.05, 5.0): a = run(12, sc, 960, 2048)
a = run(12, 1.0, 480, 2048); a = run(12, 1.0, 1920, 2048); a = run(12, 1.0, 960, 1024)
