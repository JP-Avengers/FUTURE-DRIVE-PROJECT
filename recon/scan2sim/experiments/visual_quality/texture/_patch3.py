import sys
for p in ("proj_B2.py", "devB4.py"):
    s = open(p, encoding="utf-8").read()
    a = s.index("    rays = o3d.t.geometry.RaycastingScene.create_rays_pinhole"); b = s.index("zr[~np.isfinite(zr)] = 0")
    new = """    uu, vv = np.meshgrid(np.arange(RW), np.arange(RH)); dc = np.stack([(uu - Kr[0, 2]) / Kr[0, 0], (vv - Kr[1, 2]) / Kr[1, 1], np.ones(uu.shape)], -1).astype(np.float32)   # z = 1 -> t_hit is the depth
    rays = np.concatenate([np.broadcast_to(t, dc.shape), dc @ R.T], -1).astype(np.float32); zr = rs.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy(); """
    s = s[:a] + new + s[b:]; open(p, "w", encoding="utf-8").write(s); print("ok", p)
