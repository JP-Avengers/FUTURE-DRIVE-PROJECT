import os
import sys, json, time, numpy as np, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
sys.path.insert(0, ".")
tag, outd = sys.argv[1], sys.argv[2]; job = {"lab": s2c.LAB, "cor": s2c.CORRIDOR}[tag]
d = s2c.load(job); P = d["P_fix"]; base = job + "/build/mesh_raw.ply"; R = {}
import viol_lib
flags = lambda V: viol_lib.flags(d, P, V)
t0 = time.time()
R["before"] = dict(components=s2c.components(base), violation=s2c.violation_rate(d, base, P))
R["after"] = dict(components=s2c.components(outd + "/clean.ply"), violation=s2c.violation_rate(d, outd + "/clean.ply", P))
print(time.time() - t0, json.dumps(R), flush=True)
# paired, all vertices: where do violations sit?
mb = o3d.io.read_triangle_mesh(base); Vb = np.asarray(mb.vertices)
fb = flags(Vb); mr = o3d.io.read_triangle_mesh(outd + "/removed.ply"); Vr = np.asarray(mr.vertices); fr_ = flags(Vr)
mc = o3d.io.read_triangle_mesh(outd + "/clean.ply"); Vc = np.asarray(mc.vertices); fc = flags(Vc)
R["paired_all_vertices"] = dict(before_pct=round(100 * fb.mean(), 3), after_pct=round(100 * fc.mean(), 3), removed_vertices=len(Vr), removed_violated_pct=round(100 * fr_.mean(), 2),
                                 violating_vertices_before=int(fb.sum()), violating_vertices_after=int(fc.sum()), violating_in_removed=int(fr_.sum()))
# retention check by re-clustering the removed mesh
ids, cnt, area = mr.cluster_connected_triangles(); ids = np.asarray(ids); cnt = np.asarray(cnt); T = np.asarray(mr.triangles); Vr = np.asarray(mr.vertices)
side = np.array([ (Vr[T[ids == c].ravel()].max(0) - Vr[T[ids == c].ravel()].min(0)).max() for c in range(len(cnt))]) if len(cnt) < 2000 else None
R["retention_removed"] = dict(pieces=len(cnt), max_tris=int(cnt.max()), max_bbox_side_m=None if side is None else round(float(side.max()), 3), min_tris=int(cnt.min()))
json.dump(R, open(outd + "/measure.json", "w"), indent=1); print(json.dumps(R, indent=1))
