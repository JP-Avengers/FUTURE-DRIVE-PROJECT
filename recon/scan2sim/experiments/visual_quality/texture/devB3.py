import sys, os, json, time, numpy as np, cv2, open3d as o3d
import txu; import s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]; z = np.load("B_lab/mesh_uv.npz"); V, F, uv, C, Nn = z["V"], z["F"], z["uv"], z["C"], z["N"]
ks = json.load(open("B_lab/t4k_f200/frames.json"))[::5][:12]; fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks])
tm = o3d.t.geometry.TriangleMesh(); tm.vertex["positions"] = o3d.core.Tensor(V); tm.triangle["indices"] = o3d.core.Tensor(F); tm.triangle["texture_uvs"] = o3d.core.Tensor(uv)
def mk(k):
    im = cv2.resize(fr[int(d["row"][k])], (960, 720), interpolation=cv2.INTER_AREA); fx, fy, cx, cy = d["Kfull"][k] * .5
    return (o3d.t.geometry.Image(np.ascontiguousarray(im)), o3d.core.Tensor(np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), o3d.core.float64), o3d.core.Tensor(np.linalg.inv(P[k]), o3d.core.float64))
def run(L): return tm.project_images_to_albedo([x[0] for x in L], [x[1] for x in L], [x[2] for x in L], tex_size=2048, update_material=False).as_tensor().numpy().astype(np.float32)
L = [mk(k) for k in ks]; single = [run([x]) for x in L]; allv = run(L)
cnt = sum((s.max(2) > 0).astype(int) for s in single); best = np.max(np.stack([s.sum(2) for s in single]), 0) / 3; mean_vis = sum(single) / np.maximum(cnt, 1)[..., None]
for c in range(0, 6):
    m = cnt == c
    if m.sum() < 100: continue
    print(f"texels seen by {c} single-frame runs: {100 * m.mean():.1f}%  all-run mean {allv[m].mean():.1f}  mean of the single runs that saw it {mean_vis[m].mean():.1f}  ratio {allv[m].mean() / max(mean_vis[m].mean(), 1e-6):.2f}  all-run nonzero {100 * (allv[m].max(1) > 0).mean():.0f}%")
print("single-run nonzero %", [round(100 * float((s.max(2) > 0).mean()), 1) for s in single])
cv2.imwrite("B_lab/dev_single0.jpg", single[0][::2, ::2, ::-1])
