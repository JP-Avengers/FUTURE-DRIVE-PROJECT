import sys, numpy as np, open3d as o3d
src, dst = sys.argv[1], sys.argv[2]; mn = int(sys.argv[3]) if len(sys.argv) > 3 else 200
m = o3d.io.read_triangle_mesh(src); ids, cnt, area = m.cluster_connected_triangles(); ids = np.asarray(ids); cnt = np.asarray(cnt)
m.remove_triangles_by_mask(cnt[ids] < mn); m.remove_unreferenced_vertices(); o3d.io.write_triangle_mesh(dst, m); print(dst, len(m.triangles))
