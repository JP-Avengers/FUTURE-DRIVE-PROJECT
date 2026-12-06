import numpy as np, open3d as o3d, itertools
A = o3d.io.read_triangle_mesh("sub_legacy.ply"); B = o3d.io.read_triangle_mesh("sub_tensor/mesh_w0.ply")
sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(A))
pts = np.asarray(B.sample_points_uniformly(60000).points, np.float32)
res = []
for s in itertools.product([-0.01, 0, 0.01], repeat=3):
    dd = sc.compute_distance(o3d.core.Tensor(pts + np.array(s, np.float32))).numpy(); res.append((float(np.median(dd))*1000, s))
for r in sorted(res)[:5]: print(r)
print([r for r in res if r[1] == (0,0,0)])
