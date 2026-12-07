"""측정: 지금 판(Sheet)이 안 붙은 '평평한 수직 판' 후보 — 몇 개인지, 얼마나 평평 · 네모 · 수직인지. 고치지 않고 재기만 함.
python census.py <작업> <vt 출력> [그림 폴더] [--horiz] [--min-area=0.35] [--seeds=1] [--name=census.json]      → <vt 출력>/<이름>
vt_panels.py 에 줄 후보:  --min-area=0.12 --seeds=3 --name=census_small.json  ·  --horiz --seeds=3
--seeds: 후보 찾기(RANSAC)는 난수라 입력이 조금만 달라도 다른 후보가 나옴 → 씨앗 여러 개의 후보를 모두 모음 (겹치는 것은 vt_panels 가 평면을 다시 맞춰 하나로 봄)"""
import sys, os, json, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, open3d as o3d, vtc, vt
from scipy import ndimage as ndi
opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)
pos = [a for a in sys.argv[1:] if not a.startswith("--")]; job, out = pos[0], pos[1]; pic = pos[2] if len(pos) > 2 else None
SEEDS, MINA = int(opt("seeds", 1)), float(opt("min-area", 0.35))
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; drop = np.load(os.path.join(out, "visual_drop.npy"))
c, n, ar = vt.face_data(V, F); planes, th = vt.find_planes(c, n, ar, lambda s: None)
HZ = "--horiz" in sys.argv                                                                 # --horiz: 가구 윗면 (책상 · 선반) 후보
free = ((~drop) & (n[:, 2] > 0.8) & (c[:, 2] > 0.3) & (c[:, 2] < 1.6)) if HZ else ((~drop) & (np.abs(n[:, 2]) < 0.35) & (c[:, 2] > 0.25) & (c[:, 2] < 2.6))
idx = np.nonzero(free)[0]; pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(c[idx])); rows = []
for it in range(40 * SEEDS):
    if it % 40 == 0: o3d.utility.random.seed(int(opt("seed0", 0)) + it // 40); left = np.arange(len(idx)); stop = False      # 씨앗마다 처음부터 (같은 입력 · 같은 씨앗이면 같은 후보)
    if stop: continue
    if len(left) < 800: stop = True; continue
    sub = pc.select_by_index(left.tolist()); model, inl = sub.segment_plane(0.015, 3, 400)
    if len(inl) < 500: stop = True; continue
    inl = left[np.array(inl)]; nn = np.array(model[:3]); nn /= np.linalg.norm(nn)
    lab = np.array(sub.select_by_index([]).points)                                        # (빈 호출: 버전 차이 피함)
    cl = np.array(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(c[idx[inl]])).cluster_dbscan(0.06, 8))
    for k in range(cl.max() + 1):
        m = idx[inl[cl == k]]; area = float(ar[m].sum())
        if area < MINA: continue
        P = c[m]; w = ar[m]; mu = np.average(P, 0, weights=w); u_, s_, vt_ = np.linalg.svd((P - mu) * np.sqrt(w)[:, None], full_matrices=False); nf = vt_[2]
        if nf @ n[m].T @ w < 0: nf = -nf                                                 # 면이 보는 쪽
        res = np.abs((P - mu) @ nf); tilt = math.degrees(math.asin(min(1.0, abs(nf[2]))))
        yaw = math.degrees(math.atan2(nf[1], nf[0])); dyaw = (yaw - math.degrees(th) + 45) % 90 - 45       # 벽 방향과의 차 (도)
        if HZ: tilt = math.degrees(math.acos(min(1.0, abs(nf[2])))); e1 = np.array([math.cos(th), math.sin(th), 0.0]); e1 -= nf * (e1 @ nf); e1 /= np.linalg.norm(e1); e2 = np.cross(nf, e1)
        else: e1 = np.cross([0, 0, 1.0], nf); e1 /= np.linalg.norm(e1); e2 = np.cross(nf, e1)
        x, y = (P - mu) @ e1, (P - mu) @ e2; x0, x1, y0, y1 = np.percentile(x, 1), np.percentile(x, 99), np.percentile(y, 1), np.percentile(y, 99)
        g = 0.02; W, H = int((x1 - x0) / g) + 1, int((y1 - y0) / g) + 1; ok = (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
        occ = np.zeros((H, W)); np.add.at(occ, (((y[ok] - y0) / g).astype(int).clip(0, H - 1), ((x[ok] - x0) / g).astype(int).clip(0, W - 1)), w[ok])
        mask = ndi.binary_closing(occ > g * g * 0.3, iterations=2); rect = float(mask.mean())
        rows.append(dict(area=round(area, 2), w=round(x1 - x0, 2), h=round(y1 - y0, 2), tilt_deg=round(tilt, 1), yaw_off_deg=round(dyaw, 1), res_med_cm=round(100 * float(np.median(res)), 2),
                         res_p95_cm=round(100 * float(np.percentile(res, 95)), 2), rect=round(rect, 2), bottom_m=round(float(mu[2] + y0 * e2[2]), 2), z=round(float(mu[2]), 2), center=np.round(mu, 2).tolist(), n=np.round(nf, 3).tolist(), d=round(float(mu @ nf), 3)))
    left = np.setdiff1d(left, inl, assume_unique=False)
rows.sort(key=lambda r: -r["area"]); json.dump(rows, open(os.path.join(out, opt("name", "census_horiz.json" if HZ else "census.json")), "w"), indent=1)
print(f"서 있는 면 가운데 판이 안 붙은 넓이 {ar[idx].sum():.1f} m² · 평평한 조각 후보 {len(rows)}개")
for i, r in enumerate(rows[:16]): print(i, r)
if pic:
    os.makedirs(pic, exist_ok=True); cam = vtc.cameras(job); sc = vtc.Scene(vtc.base_parts(G)); Tc = cam["T"]; cen = Tc[:, :3, 3]; fwd = Tc[:, :3, 2]
    need = []
    for i, r in enumerate(rows[:8]):
        mu, nf = np.array(r["center"]), np.array(r["n"]); dv = mu - cen; dist = np.linalg.norm(dv, axis=1); look = (dv * fwd).sum(1) / dist; front = -(dv @ nf) / dist
        score = np.where((dist > 1.0) & (dist < 3.0) & (look > 0.9) & (front > 0.5), look + front - 0.2 * np.abs(dist - 1.8), -9); k = int(np.argmax(score))
        if score[k] > -9: need.append((i, k))
    fr = vt.read_frames(cam["video"], [cam["row"][k] for _, k in need]); tiles = []
    for i, k in need:
        ph = cv2.resize(fr[int(cam["row"][k])], (400, 300), interpolation=cv2.INTER_AREA); im = sc.view(Tc[k], cam["K"], (400, 300))[0]
        t = np.hstack([ph, im]); cv2.putText(t, f"#{i} kf{k}", (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2); tiles.append(t)
    if tiles: cv2.imwrite(os.path.join(pic, "candidates.jpg"), np.vstack(tiles)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80]); print("그림에 넣은 후보(번호, 키프레임):", need)
