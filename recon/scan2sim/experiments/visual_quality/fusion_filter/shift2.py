import numpy as np, open3d as o3d, itertools
A = o3d.io.read_triangle_mesh("sub_legacy.ply"); B = o3d.io.read_triangle_mesh("sub_tensor/mesh_w0.ply")
sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(A))
pts = np.asarray(B.sample_points_uniformly(60000).points, np.float32)
def m(s): return float(np.median(sc.compute_distance(o3d.core.Tensor(pts + np.array(s, np.float32))).numpy()))*1000
for ax in range(3):
    print(ax, [(round(z,4), round(m([z if i==ax else 0 for i in range(3)]),2)) for z in np.arange(-0.01, 0.0201, 0.0025)])
