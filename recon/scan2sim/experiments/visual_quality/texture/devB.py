import sys, os, json, time, numpy as np, cv2, open3d as o3d
import txu; import s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]; z = np.load("B_lab/mesh_uv.npz"); V, F, uv, C, Nn = z["V"], z["F"], z["uv"], z["C"], z["N"]
ks = json.load(open("B_lab/t4k_f200/frames.json"))[::5][:40]; fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks]); s = 0.5
tm = o3d.t.geometry.TriangleMesh(); tm.vertex["positions"] = o3d.core.Tensor(V); tm.triangle["indices"] = o3d.core.Tensor(F); tm.triangle["texture_uvs"] = o3d.core.Tensor(uv)
def mk(k):
    im = cv2.resize(fr[int(d["row"][k])], (960, 720), interpolation=cv2.INTER_AREA); fx, fy, cx, cy = d["Kfull"][k] * s
    return o3d.t.geometry.Image(np.ascontiguousarray(im)), o3d.core.Tensor(np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), o3d.core.float64), o3d.core.Tensor(np.linalg.inv(P[k]), o3d.core.float64)
for n in (1, 4, 12, 40):
    L = [mk(k) for k in ks[:n]]; t0 = time.time()
    a = tm.project_images_to_albedo([x[0] for x in L], [x[1] for x in L], [x[2] for x in L], tex_size=2048, update_material=False).as_tensor().numpy()
    nz = a.max(2) > 0; print(n, "frames", a.dtype, a.shape, "nonzero %.1f%%" % (100 * nz.mean()), "mean of nonzero", a[nz].mean(0).round(1), "p99", np.percentile(a[nz], 99), "time %.1f" % (time.time() - t0), "peak", txu.peak_mb(), flush=True)
    cv2.imwrite(f"B_lab/dev_{n}.jpg", a[::2, ::2, ::-1])
print("photo mean", np.mean([fr[int(d["row"][k])].mean() for k in ks[:12]]))
