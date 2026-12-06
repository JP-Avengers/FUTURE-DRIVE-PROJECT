import sys, os, json, time, numpy as np, cv2, open3d as o3d
import txu; import s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]; z = np.load("B_lab/mesh_uv.npz"); V, F, uv, C, Nn = z["V"], z["F"], z["uv"], z["C"], z["N"]; TEX = 2048
ks = json.load(open("B_lab/t4k_f200/frames.json"))[::25]
tm = o3d.t.geometry.TriangleMesh(); tm.vertex["positions"] = o3d.core.Tensor(V); tm.triangle["indices"] = o3d.core.Tensor(F); tm.vertex["normals"] = o3d.core.Tensor(Nn); tm.triangle["texture_uvs"] = o3d.core.Tensor(uv)
bk = tm.bake_vertex_attr_textures(TEX, {"positions", "normals"}, margin=2.0, fill=0.0); pos, nor = bk["positions"].numpy(), bk["normals"].numpy(); valid = np.abs(nor).sum(2) > 0; ti = np.nonzero(valid.ravel())[0]
X = pos.reshape(-1, 3)[ti].astype(np.float32); Nt = nor.reshape(-1, 3)[ti]; Nt /= np.maximum(np.linalg.norm(Nt, axis=1, keepdims=True), 1e-6)
rs = o3d.t.geometry.RaycastingScene(); rs.add_triangles(o3d.core.Tensor(V), o3d.core.Tensor(F.astype(np.uint32))); w_, h_ = 256, 192
for RW in (480,):
  RH = RW * 3 // 4
  for k in ks:
    fx, fy, cx, cy = d["Kfull"][k]; R, t = P[k][:3, :3].astype(np.float32), P[k][:3, 3].astype(np.float32)
    Xc = (X - t) @ R; zc = Xc[:, 2]; i = np.nonzero((zc > 0.25) & (zc < 5.0))[0]; u = Xc[i, 0] / zc[i] * fx + cx; v = Xc[i, 1] / zc[i] * fy + cy
    m = (u > 8) & (u < 1911) & (v > 8) & (v < 1431); i, u, v = i[m], u[m], v[m]; zi = zc[i]; n0 = len(i)
    Kr = np.array([[fx * RW / 1920, 0, (cx + .5) * RW / 1920 - .5], [0, fy * RH / 1440, (cy + .5) * RH / 1440 - .5], [0, 0, 1]])
    uu, vv = np.meshgrid(np.arange(RW), np.arange(RH)); dc = np.stack([(uu - Kr[0, 2]) / Kr[0, 0], (vv - Kr[1, 2]) / Kr[1, 1], np.ones(uu.shape)], -1).astype(np.float32)   # z = 1 -> t_hit is the depth
    rays = np.concatenate([np.broadcast_to(t, dc.shape), dc @ R.T], -1).astype(np.float32); zr = rs.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy(); zr[~np.isfinite(zr)] = 0
    zmax, zmin = cv2.dilate(zr, np.ones((5, 5), np.uint8)), cv2.erode(zr, np.ones((5, 5), np.uint8)); edge = ((zmax - zmin) > 0.06 * np.maximum(zr, 0.3)) | (zmin <= 0)
    ur, vr = np.clip(np.round((u + .5) * RW / 1920 - .5).astype(int), 0, RW - 1), np.clip(np.round((v + .5) * RH / 1440 - .5).astype(int), 0, RH - 1)
    dz = zr[vr, ur] - zi; a = np.abs(dz) < 0.02 + 0.01 * zi; a2 = np.abs(dz) < 0.05 + 0.02 * zi; e = edge[vr, ur]
    ds = cv2.imread(d["fr"]["depth"][k], cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000; us, vs = np.clip(np.round(u * w_ / 1920).astype(int), 0, w_ - 1), np.clip(np.round(v * h_ / 1440).astype(int), 0, h_ - 1); dd = ds[vs, us]
    s_ok = (dd <= 0) | (np.abs(dd - zi) < 0.04 + 0.01 * zi); dirv = t - X[i]; cosv = (dirv * Nt[i]).sum(1) / np.linalg.norm(dirv, axis=1)
    print(f"RW {RW} k {k}: in frustum {n0}  depth-ok {100*a.mean():.0f}% (loose {100*a2.mean():.0f}%)  of those: not-edge {100*(~e[a]).mean():.0f}%  sensor-ok {100*s_ok[a].mean():.0f}% (no sensor depth {100*(dd[a]<=0).mean():.0f}%)  cos>0.2 {100*(cosv[a]>0.2).mean():.0f}%  cos<-0.2 {100*(cosv[a]<-0.2).mean():.0f}%  edge px {100*edge.mean():.0f}%  median dz of loose {np.median(dz[a2])*100:.1f} cm")
