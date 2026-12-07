"""막대로 바꾼 기둥 둘레에서, 깊이가 '가는 띠'로 본 점이 결과물 면 3 cm 안에 있는 비율 (전 · 후).  python post_metric.py <작업> <전 출력> <후 출력>
(가는 띠 = vt_posts.py 와 같은 정의. 후 출력의 result.json 에 적힌 기둥마다, 축에서 15 cm 안 · 기둥 높이 범위의 점만 셈)"""
import sys, os, json, glob
here = os.path.dirname(os.path.abspath(__file__)); job, a, b = sys.argv[1:4]; argv = sys.argv; sys.argv = [argv[0], job, a, b, "--dry"]
exec(open(os.path.join(here, "vt_posts.py"), encoding="utf-8").read().split("# 1) 가는 띠를 모두 모음")[0].replace("__file__", "os.path.join(here, 'vt_posts.py')"))
posts = json.load(open(os.path.join(b, "result.json"), encoding="utf-8"))["posts"]; P = []
for k in range(N):
    if min(np.linalg.norm(T[k][:2, 3] - p["xy"]) for p in posts) > 4: continue
    D = vtc.read_depth(cam["depth"][k]); (j, i0, i1, z, wid), _ = thin_runs(D)
    for jj, x0, x1 in zip(j, i0, i1):
        u = np.arange(x0, x1 + 1); zz = D[jj, u]; P.append((np.stack([(u - cx) / fx * zz, (jj - cy) / fy * zz, zz], 1)) @ T[k][:3, :3].T + T[k][:3, 3])
P = np.vstack(P); near = np.zeros(len(P), bool)
for p in posts: near |= (np.linalg.norm(P[:, :2] - p["xy"], axis=1) < 0.15) & (P[:, 2] > p["z0"]) & (P[:, 2] < p["z1"])
P = P[near].astype(np.float32); out = {}
for name, o in (("전", a), ("후", b)):
    drop = np.load(os.path.join(o, "visual_drop.npy")); sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F[~drop].astype(np.uint32)))
    for f_ in sorted(glob.glob(os.path.join(o, "sheet_*.npz"))): sh = np.load(f_); sc.add_triangles(o3d.core.Tensor(sh["v"].astype(np.float32)), o3d.core.Tensor(sh["f"].astype(np.uint32)))
    d = sc.compute_distance(o3d.core.Tensor(P)).numpy(); out[name] = dict(within_3cm=round(float((d < 0.03).mean()), 3), median_cm=round(float(np.median(d)) * 100, 2), p90_cm=round(float(np.percentile(d, 90)) * 100, 2))
print(json.dumps(dict(points=len(P), **out), ensure_ascii=False))
