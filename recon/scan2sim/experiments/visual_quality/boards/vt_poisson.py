"""남아 있는 원래 메쉬를 통째로 다시 만듦 (포아송 표면 재구성): 구멍은 메워지고, 떨어진 조각은 이어지거나 사라지고, 겹친 층은 하나로 합쳐짐.
python vt_poisson.py <작업> <vt 출력(바탕)> <새 출력> [--depth=10] [--reach=0.05] [--dry]
- 재료: 남아 있는 원래 면의 정점 · 법선 · 색. 곧은 도형으로 이미 바꾼 것(판 · 상자 · 책장 · 책상)은 건드리지 않음.
- 포아송은 뚫려 있어야 할 곳에도 막을 친다 → 새 면 가운데 원래 정점에서 reach 넘게 떨어진 것은 잘라 냄(지름이 reach 의 두 배쯤 되는 구멍까지만 메워짐).
- 결과: 원래 면은 모두 빼고(visual_drop 전부) 새 면을 정점 색 메쉬 extra_NNN.npz 로 더함."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, open3d as o3d, vtc, vt
from scipy.spatial import cKDTree
opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DEPTH, REACH = int(opt("depth", 10)), opt("reach", 0.05); t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; drop = np.load(os.path.join(src, "visual_drop.npy")); Fk = F[~drop]; c, n, ar = vt.face_data(V, Fk)
vn = np.zeros((len(V), 3)); [np.add.at(vn, Fk[:, k], n * ar[:, None]) for k in range(3)]; used = np.unique(Fk); vn = vn[used] / (np.linalg.norm(vn[used], axis=1, keepdims=True) + 1e-12)
pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(V[used].astype(np.float64))); pc.normals = o3d.utility.Vector3dVector(vn); pc.colors = o3d.utility.Vector3dVector(np.clip(C[used], 0, 1).astype(np.float64))
with o3d.utility.VerbosityContextManager(o3d.utility.VerbosityLevel.Error): mesh, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=DEPTH, linear_fit=True)
pv, pf, pcol = np.asarray(mesh.vertices), np.asarray(mesh.triangles), np.asarray(mesh.vertex_colors); d = cKDTree(V[used]).query(pv, distance_upper_bound=REACH + 0.01)[0]; keep = (d[pf] <= REACH).all(1); pf = pf[keep]
u2 = np.unique(pf); remap = np.full(len(pv), -1); remap[u2] = np.arange(len(u2)); ev, ef, ec = pv[u2].astype(np.float32), remap[pf], pcol[u2].astype(np.float32)
def comps(v, f):
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v.astype(np.float64)), o3d.utility.Vector3iVector(f)); cl, cn, ca = m.cluster_connected_triangles(); ca = np.asarray(ca); e = np.sort(np.vstack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), 1); _, cnt = np.unique(e, axis=0, return_counts=True)
    return dict(pieces=int(len(ca)), small_pieces=int((ca < 0.03).sum()), area_m2=round(float(ca.sum()), 1), open_edges=int((cnt == 1).sum()))
st = dict(depth=DEPTH, reach=REACH, before=comps(V, Fk), after=comps(ev, ef), s=round(time.time() - t0, 1)); print(json.dumps(st, ensure_ascii=False))
if "--dry" in sys.argv: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); np.save(os.path.join(out, "visual_drop.npy"), np.ones(len(F), bool)); np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=ev, f=ef, c=ec)
res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); res["poisson"] = st; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
