"""The engine's existing rule (pipeline/glb_to_usd.py drop_floating, float_h_m 0.3, float_max_tris 20000) applied to the same mesh (scene frame = T_scene @ map, ground from ground.npz if present, else 0 as the engine does)."""
import sys, os, json, numpy as np, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
sys.path.insert(0, "."); import clean, viol_lib
sys.path.insert(0, "<REPO>/recon")
from pipeline.mesh_utils import Ground
tag = sys.argv[1]; job = {"lab": s2c.LAB, "cor": s2c.CORRIDOR}[tag]; d = s2c.load(job); P = d["P_fix"]
out = f"out_eng_{tag}"; os.makedirs(out, exist_ok=True)
m = o3d.io.read_triangle_mesh(job + "/build/mesh_raw.ply"); V = np.asarray(m.vertices); F = np.asarray(m.triangles)
T = d["T_scene"]; Vs = V @ T[:3, :3].T + T[:3, 3]
gp = job + "/build/ground.npz"; ground = Ground.load(gp) if os.path.exists(gp) else None
rel = Vs[:, 2] - (ground.height(Vs[:, :2]) if ground is not None else 0.0)
tl, cnt, area = m.cluster_connected_triangles(); tl = np.asarray(tl); cnt = np.asarray(cnt); area = np.asarray(area)
low = np.full(len(cnt), np.inf); np.minimum.at(low, tl, rel[F].min(1))
drop = (low > 0.3) & (cnt < 20000)
tri_drop = drop[tl]
kept = clean.sub_mesh(m, ~tri_drop); dropped = clean.sub_mesh(m, tri_drop)
o3d.io.write_triangle_mesh(out + "/kept.ply", kept); o3d.io.write_triangle_mesh(out + "/dropped.ply", dropped)
Vd = np.asarray(dropped.vertices); fd = viol_lib.flags(d, P, Vd)
vl = np.full(len(V), -1); vl[F.ravel()] = np.repeat(tl, 3)
ext = np.array([ (V[vl == c].max(0) - V[vl == c].min(0)) for c in np.flatnonzero(drop)]) if drop.sum() < 3000 else None
big = np.flatnonzero(drop)[np.argsort(-cnt[drop])][:10]
st = dict(components=len(cnt), dropped_components=int(drop.sum()), dropped_tris=int(cnt[drop].sum()), dropped_tri_pct=round(100 * cnt[drop].sum() / cnt.sum(), 2), dropped_area_pct=round(100 * area[drop].sum() / area.sum(), 2),
          dropped_viol_vertex_pct=round(100 * float(fd.mean()), 1) if len(fd) else None, dropped_over_300_tris=int((drop & (cnt > 300)).sum()), dropped_over_2000_tris=int((drop & (cnt > 2000)).sum()),
          ground="ground.npz" if ground is not None else "none (z=0)", biggest=[dict(tris=int(cnt[c]), lowest_above_floor_m=round(float(low[c]), 2), bbox_cm=[round(100 * float(x)) for x in (V[vl == c].max(0) - V[vl == c].min(0))]) for c in big])
json.dump(st, open(out + "/stats.json", "w"), indent=1); print(json.dumps(st, indent=1))
