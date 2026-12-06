import os
import sys, json, numpy as np, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
sys.path.insert(0, "."); import clean, viol_lib
tag = sys.argv[1]; job = {"lab": s2c.LAB, "cor": s2c.CORRIDOR}[tag]; d = s2c.load(job); P = d["P_fix"]
base = job + "/build/mesh_raw.ply"; m = o3d.io.read_triangle_mesh(base); Vb = np.asarray(m.vertices); fb = viol_lib.flags(d, P, Vb)
variants = {
 "A_recipe(1+2+3)": dict(),
 "B_step1_only": dict(step2=False),
 "C_step1_literal_no_tinyNeighbours": dict(step2=False, tiny_neighbors_count=False),
 "D_1+2_tris_lt500": dict(small_tris=500),
 "E_1+2_tris_lt200_side_lt0.2": dict(small_tris=200, small_side=0.2),
 "F_1+2_ignore_tiny_neighbours": dict(tiny_neighbors_count=False),
}
fields = None; res = {}
for name, kw in variants.items():
    out = f"sweep_{tag}/{name}"
    st, fields = clean.clean(base, out, fields=fields, log=lambda s: None, **kw)
    mr = o3d.io.read_triangle_mesh(out + "/removed.ply"); Vr = np.asarray(mr.vertices); fr = viol_lib.flags(d, P, Vr) if len(Vr) else np.zeros(0, bool)
    cc = s2c.components(out + "/clean.ply")
    res[name] = dict(deleted_comp=st["deleted_components"], deleted_tri_pct=st["deleted_tri_pct"], deleted_area_pct=st["deleted_area_pct"], max_removed_tris=st["deleted_max_tris"], max_removed_side_cm=round(100 * st["deleted_max_side_m"], 1),
                     small_pieces_after=cc["small_pieces"], small_area_pct_after=cc["small_area_pct"], viol_paired_before=round(100 * fb.mean(), 3), viol_paired_after=round(100 * (fb.sum() - fr.sum()) / (len(Vb) - len(Vr)), 3),
                     removed_viol_pct=round(100 * fr.mean(), 1) if len(fr) else None)
    print(name, json.dumps(res[name]), flush=True)
json.dump(res, open(f"sweep_{tag}.json", "w"), indent=1)
