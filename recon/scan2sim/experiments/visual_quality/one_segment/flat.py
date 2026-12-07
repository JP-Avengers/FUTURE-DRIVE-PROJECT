"""잼: 작은 직육면체(바닥의 본체 · 상자) 자리에서, 한 구간만 합친 메쉬가 전체를 합친 메쉬보다 면이 평평한가.  python flat.py <이름=ply> <이름=ply> ... [--center=x,y --r=0.6]
바닥(높이 8 cm 아래)을 뺀 면에서 평면 조각(1 cm 안 · 0.03 m² 넘음)을 찾아: 조각 수 · 평평한 넓이 · 거칠기(그 평면 4 cm 안에 있는 면들의 거리 rms)"""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, open3d as o3d, vt
CEN = next((np.array([float(x) for x in a[9:].split(",")]) for a in sys.argv if a.startswith("--center=")), None); RAD = next((float(a[4:]) for a in sys.argv if a.startswith("--r=")), 0.6)
for a in [a for a in sys.argv[1:] if not a.startswith("--")]:
    name, p = a.split("=", 1); m = o3d.io.read_triangle_mesh(p); V, F = np.asarray(m.vertices), np.asarray(m.triangles); c, n, ar = vt.face_data(V, F); zf = np.percentile(V[:, 2], 1)
    keep = (c[:, 2] > zf + 0.08) & ((np.linalg.norm(c[:, :2] - CEN, axis=1) < RAD) & (c[:, 2] < zf + 1.3) if CEN is not None else True); c, n, ar = c[keep], n[keep], ar[keep]; left = np.arange(len(c)); pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(c)); o3d.utility.random.seed(0); rows = []
    for it in range(15):
        if len(left) < 200: break
        model, inl = pc.select_by_index(left.tolist()).segment_plane(0.01, 3, 500)
        if len(inl) < 100: break
        inl = left[np.array(inl)]; cl = np.array(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(c[inl])).cluster_dbscan(0.04, 6))
        for k in range(cl.max() + 1):
            I = inl[cl == k]; area = float(ar[I].sum())
            if area < 0.03: continue
            mu = np.average(c[I], 0, weights=ar[I]); nf = np.linalg.svd((c[I] - mu) * np.sqrt(ar[I])[:, None], full_matrices=False)[2][2]; e1 = np.linalg.svd((c[I] - mu), full_matrices=False)[2][0]; e2 = np.cross(nf, e1)
            x, y = (c[I] - mu) @ e1, (c[I] - mu) @ e2; X, Y, dd = (c - mu) @ e1, (c - mu) @ e2, (c - mu) @ nf; band = (np.abs(dd) < 0.04) & (X > x.min()) & (X < x.max()) & (Y > y.min()) & (Y < y.max())
            rows.append(dict(area=round(area, 3), up=round(abs(float(nf[2])), 2), rough_cm=round(float(np.sqrt(np.average(dd[band] ** 2, weights=ar[band]))) * 100, 2), z=round(float(mu[2] - zf), 2), xy=np.round(mu[:2], 2).tolist()))
        left = np.setdiff1d(left, inl)
    tot = float(ar.sum()); fa = sum(r["area"] for r in rows); rg = sum(r["area"] * r["rough_cm"] for r in rows) / max(fa, 1e-9)
    print(name, json.dumps(dict(surface_m2=round(tot, 2), flat_pieces=len(rows), flat_m2=round(fa, 2), flat_share=round(fa / tot, 2), rough_cm=round(rg, 2)), ensure_ascii=False))
    for r in sorted(rows, key=lambda r: -r["area"])[:8]: print("   ", r)
