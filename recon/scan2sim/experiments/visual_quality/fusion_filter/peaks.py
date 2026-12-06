import numpy as np, open3d as o3d
for p in ("sub_legacy.ply", "sub_tensor/mesh_w0.ply"):
    V = np.asarray(o3d.io.read_triangle_mesh(p).vertices)
    for ax in (2,):
        h, e = np.histogram(V[:,ax], bins=np.arange(-1, 4, 0.002)); idx = np.argsort(h)[::-1][:6]
        print(p, ax, sorted([(round(float(e[i]),3), int(h[i])) for i in idx]))
    print(" mean z mod 0.02 (vertex lattice):", np.round(np.mean(np.mod(V[:,2],0.02)),4), np.round(np.mean(np.mod(V[:,0],0.02)),4))
