"""(B) step 1: clean + simplify the scan mesh and make a UV atlas.  python prep_B.py <job> <out> [tris=300000] [atlas=8192] [parts=8]"""
import sys, os, json, time, numpy as np, open3d as o3d
import txu; import s2c
job, out = sys.argv[1], sys.argv[2]; kw = dict(a.split("=") for a in sys.argv[3:]); TRIS, ATLAS, PARTS = int(kw.get("tris", 300000)), int(kw.get("atlas", 8192)), int(kw.get("parts", 8))
os.makedirs(out, exist_ok=True); T = {}; t0 = time.time()
m = o3d.io.read_triangle_mesh(os.path.join(job, "build", "mesh_raw.ply")); n0 = len(m.triangles)
ids, cnt, area = m.cluster_connected_triangles(); ids, cnt = np.asarray(ids), np.asarray(cnt)
m.remove_triangles_by_mask(cnt[ids] < int(kw.get("minpiece", 200))); m.remove_unreferenced_vertices(); n1 = len(m.triangles); T["read_clean"] = time.time() - t0
t0 = time.time(); m = m.simplify_quadric_decimation(TRIS)
for _ in range(3):
    m.remove_degenerate_triangles(); m.remove_duplicated_triangles(); m.remove_duplicated_vertices(); m.remove_non_manifold_edges(); m.remove_unreferenced_vertices()
ids, cnt, area = m.cluster_connected_triangles(); ids, cnt = np.asarray(ids), np.asarray(cnt); m.remove_triangles_by_mask(cnt[ids] < 20); m.remove_unreferenced_vertices()
m.compute_vertex_normals(); T["simplify"] = time.time() - t0
print("tris", n0, "->", n1, "->", len(m.triangles), "edge manifold", m.is_edge_manifold(True), "vertex manifold", m.is_vertex_manifold(), flush=True)
t0 = time.time(); tm = o3d.t.geometry.TriangleMesh.from_legacy(m)
r = tm.compute_uvatlas(size=ATLAS, gutter=float(kw.get("gutter", 2)), max_stretch=float(kw.get("stretch", 0.1666)), parallel_partitions=PARTS, nthreads=int(kw.get("threads", 0))); T["uvatlas"] = time.time() - t0
uv = tm.triangle["texture_uvs"].numpy(); V, F = tm.vertex["positions"].numpy(), tm.triangle["indices"].numpy()
C = tm.vertex["colors"].numpy() if "colors" in tm.vertex else np.full_like(V, .7); Nn = tm.vertex["normals"].numpy()
a3 = np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1) / 2
e1, e2 = uv[:, 1] - uv[:, 0], uv[:, 2] - uv[:, 0]; a2 = np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]) / 2
res = dict(tris_raw=n0, tris_clean=n1, tris=int(len(F)), verts=int(len(V)), area_m2=round(float(a3.sum()), 1), atlas=ATLAS, charts=int(r[1]), max_stretch=float(r[0]), partitions=int(r[2]),
           uv_fill_pct=round(100 * float(a2.sum()), 1), texel_mm_median=round(1000 * float(np.median(np.sqrt(a3 / np.maximum(a2, 1e-12)))) / ATLAS, 2),
           seconds={k: round(v, 1) for k, v in T.items()}, peak_mb=txu.peak_mb())
np.savez(os.path.join(out, "mesh_uv.npz"), V=V.astype(np.float32), F=F.astype(np.int32), uv=uv.astype(np.float32), C=C.astype(np.float32), N=Nn.astype(np.float32))
json.dump(res, open(os.path.join(out, "prep.json"), "w"), indent=1); print(json.dumps(res))
