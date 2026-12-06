import os
"""Which small pieces survive, and are the survivors cleaner than the deleted ones? violation rate per category (LAB or CORRIDOR)."""
import sys, json, numpy as np, open3d as o3d
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
sys.path.insert(0, "."); import viol_lib
tag = sys.argv[1]; outd = sys.argv[2]; job = {"lab": s2c.LAB, "cor": s2c.CORRIDOR}[tag]
d = s2c.load(job); P = d["P_fix"]
m = o3d.io.read_triangle_mesh(job + "/build/mesh_raw.ply"); V = np.asarray(m.vertices); F = np.asarray(m.triangles)
tl, cnt, area = m.cluster_connected_triangles(); tl = np.asarray(tl); cnt = np.asarray(cnt)
ci = np.load(outd + "/comp_info.npz"); assert len(ci["cnt"]) == len(cnt) and (ci["cnt"] == cnt).all()
vl = np.full(len(V), -1); vl[F.ravel()] = np.repeat(tl, 3)
f = viol_lib.flags(d, P, V)
nv = np.bincount(vl[vl >= 0], minlength=len(cnt)); nf = np.bincount(vl[vl >= 0], weights=f[vl >= 0], minlength=len(cnt))
ext = ci["hi"] - ci["lo"]; side = ext.max(1); diag = np.linalg.norm(ext, axis=1)
small = (side < 0.3) & (cnt < 2000); tiny = (diag < 0.1) & (cnt < 200)
cat = np.full(len(cnt), "giant/mid(>=0.3m or >=2000 tris)", object)
cat[small] = "small, kept: supported via near/rest (indirect)"
cat[small & ci["direct"] & (ci["why"] == 1)] = "small, kept: floor"
cat[small & ci["direct"] & (ci["why"] == 2)] = "small, kept: ceiling"
cat[small & ci["direct"] & (ci["why"] == 3)] = "small, kept: wall plane"
cat[ci["deleted"]] = "DELETED"
cat[ci["review"]] = "review (mid, unsupported)"
rows = []
for c in list(dict.fromkeys(cat)):
    s = cat == c; rows.append(dict(category=c, pieces=int(s.sum()), tris=int(cnt[s].sum()), tiny_pieces=int((s & tiny).sum()), viol_vertex_pct=round(100 * float(nf[s].sum() / max(nv[s].sum(), 1)), 2)))
for r in rows: print(r)
# survivors that are tiny (the classic debris): why do they survive?
print("pieces violating>=50% of their vertices (clearly 'seen through'):")
bad = (nf / np.maximum(nv, 1) >= 0.5) & (nv >= 3)
for c in list(dict.fromkeys(cat)):
    s = cat == c; print("  ", c, int((s & bad).sum()), "of", int(s.sum()))
json.dump(rows, open(outd + "/analysis.json", "w"), indent=1)
print("deleted pieces by size bin: pieces, tris, viol% of vertices")
dl = ci["deleted"]
for lo, hi in [(0, 10), (10, 50), (50, 200), (200, 500), (500, 5000)]:
    s = dl & (cnt >= lo) & (cnt < hi); print(f"  tris [{lo},{hi}): {int(s.sum())} pieces, {int(cnt[s].sum())} tris, viol {100*nf[s].sum()/max(nv[s].sum(),1):.1f} %")
print("top deleted pieces: label tris side_cm viol_frac centre")
for c in np.argsort(-cnt * dl)[:12]:
    if dl[c]: print("  ", c, cnt[c], round(100 * side[c], 1), round(nf[c] / max(nv[c], 1), 2), np.round((ci["lo"][c] + ci["hi"][c]) / 2, 2))
