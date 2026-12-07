"""바닥과 벽이 만나는 모서리를 곧게 잇기: 벽 판의 아래 끝과 바닥 판의 벽 쪽 끝이 모서리 선에 못 미쳐 그 사이에 둥글게 뭉개진 원래 면이 보이는 곳을,
두 판을 모서리 선까지 잇는 띠(벽 쪽 띠 + 바닥 쪽 띠)로 바꿈.
python vt_junctions.py <작업> <vt 출력(바탕)> <새 출력> [--gap=0.14] [--dry]
- 띠의 색은 사진이 아니라 가장 가까운 스캔 정점의 색(걸레받이 색이 그대로 남음). 예전에 판 자체를 바닥 ↔ 벽으로 늘렸을 때는 벽 밑동 색이 바닥에 묻어 흰 계단 조각이 생겼다(boards/RESULT.md) — 그래서 판은 건드리지 않고 띠를 따로 더함.
- 조건(벽을 따라 2 cm 칸마다): 벽 판이 바닥에서 gap 안까지 내려와 있고 · 바닥 판이 벽에서 gap 안까지 와 있고 · 그 사이에 두 면 어느 쪽에서도 5 cm 넘게 떨어진 면(= 구석에 놓인 물건)이 없음. 20 cm 넘게 이어진 구간만.
- 그 구간의 구석에 있던 원래 면(둥근 살)은 지움. 결과는 정점 색 메쉬 extra_NNN.npz."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, vtc, vt
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; GAP = float(next((a[6:] for a in sys.argv if a.startswith("--gap=")), 0.14)); DRY = "--dry" in sys.argv; t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); BIN, OBJ = 0.02, 0.05
def samples(i):
    """판 i 의 삼각형 변을 1 cm 마다 찍은 점 (판의 꼭짓점이 드문드문해도 가장자리가 어디까지인지 알 수 있게)"""
    s = np.load(os.path.join(src, f"sheet_{i:03d}.npz")); v, f = s["v"].astype(np.float64), s["f"]; pts = [v]
    for a, b in ((0, 1), (1, 2), (2, 0)):
        p, q = v[f[:, a]], v[f[:, b]]; L = np.linalg.norm(q - p, axis=1); k = np.maximum(1, np.ceil(L / 0.01).astype(int))
        for kk in np.unique(k):
            m = k == kk; t = (np.arange(1, kk) / kk)[None, :, None]; pts.append((p[m][:, None] * (1 - t) + q[m][:, None] * t).reshape(-1, 3))
    return np.vstack(pts)
floors = [i for i, s in enumerate(res["sheets"]) if s.get("kind") == "horiz" and s["n"][2] > 0.9 and abs(s["d"]) < 0.3]; walls = [i for i, s in enumerate(res["sheets"]) if s.get("kind") == "wall"]
if not floors or not walls: print("바닥 판 또는 벽 판이 없음"); floors = []
FP = np.vstack([samples(i) for i in floors]) if floors else np.zeros((0, 3)); z0 = float(np.median(FP[:, 2])) if len(FP) else 0.0; zf = z0 - vt.OFF; ev, ef, ec, kill = [], [], [], np.zeros(len(F), bool); base = 0; stat = []
tree = cKDTree(V); col = lambda P: C[tree.query(P)[1]]
for wi in walls:
    s = res["sheets"][wi]; nw = np.array(s["n"], float); dw = float(s["d"]); ea = np.cross([0, 0, 1.0], nw); ea /= np.linalg.norm(ea); WP = samples(wi); a = WP @ ea; b0 = float(np.median(WP @ nw - dw)); a0 = a.min(); nb = int((a.max() - a0) / BIN) + 1
    zmin = np.full(nb, np.inf); np.minimum.at(zmin, ((a - a0) / BIN).astype(int), WP[:, 2])                                   # 칸마다 벽 판의 아래 끝
    fb = FP @ nw - dw; fa = ((FP @ ea - a0) / BIN).astype(int); m = (fb > -0.02) & (fb < 0.6) & (fa >= 0) & (fa < nb); bmin = np.full(nb, np.inf); np.minimum.at(bmin, fa[m], fb[m])      # 칸마다 바닥 판이 벽에 가장 가까이 온 자리
    ok = (zmin - z0 <= GAP) & (bmin - b0 <= GAP) & ((zmin - z0 > 0.015) | (bmin - b0 > 0.015))
    if not ok.any(): continue
    zt, bt = np.where(ok, zmin, z0), np.where(ok, np.maximum(bmin, b0), b0)
    # 구석에 물건이 있는 칸은 뺌: 띠가 놓일 구석 안에 두 면 어느 쪽에서도 OBJ 넘게 떨어진 원래 면이 있으면
    cb = c @ nw - dw; ca = ((c @ ea - a0) / BIN).astype(int); inr = ~drop & (ca >= 0) & (ca < nb) & (cb > -0.03) & (cb < GAP + 0.03) & (c[:, 2] > zf - 0.03) & (c[:, 2] < z0 + GAP + 0.03); idx = np.flatnonzero(inr)
    inc = (cb[idx] < bt[ca[idx]] + 0.01) & (c[idx, 2] < zt[ca[idx]] + 0.01); objf = inc & (cb[idx] > OBJ) & (c[idx, 2] - zf > OBJ); bad = np.zeros(nb, bool); bad[ca[idx][objf]] = True; ok &= ~ndi.binary_dilation(bad, iterations=3)
    lab, k = ndi.label(ok); n_ok = 0
    for q in range(1, k + 1):
        bins = np.flatnonzero(lab == q)
        if len(bins) * BIN < 0.20: continue
        zs = ndi.median_filter(zt[bins], 5, mode="nearest"); bs = ndi.median_filter(bt[bins], 5, mode="nearest"); al = a0 + bins * BIN; ar_ = al + BIN; pt = lambda aa, bb, zz: ea * aa + nw * (bb + dw) + np.array([0, 0, 1.0]) * zz
        for j in range(len(bins)):                               # 칸마다 네모 둘: 벽 쪽 띠(모서리 선 → 벽 판 아래 끝), 바닥 쪽 띠(모서리 선 → 바닥 판 끝)
            quad_w = [pt(al[j], b0, z0), pt(ar_[j], b0, z0), pt(ar_[j], b0, zs[j]), pt(al[j], b0, zs[j])]; quad_f = [pt(al[j], b0, z0), pt(al[j], bs[j], z0), pt(ar_[j], bs[j], z0), pt(ar_[j], b0, z0)]
            for quad in (quad_w, quad_f): ev += quad; ef += [[base, base + 1, base + 2], [base, base + 2, base + 3]]; base += 4
        okb = np.zeros(nb, bool); okb[bins] = True; kill[idx[inc & okb[ca[idx]]]] = True; n_ok += len(bins)
    if n_ok: stat.append(dict(wall_sheet=wi, length_m=round(n_ok * BIN, 2)))
tot = round(sum(s_["length_m"] for s_ in stat), 2); print(f"바닥 ↔ 벽 모서리를 이은 길이 {tot} m (벽 판 {len(stat)}개) · 지운 면 {int(kill.sum())} · {time.time() - t0:.0f}초"); [print("  ", s_) for s_ in stat]
if DRY: sys.exit()
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if ev:
    ev = np.array(ev, np.float32); np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=ev, f=np.array(ef, np.int64), c=col(ev).astype(np.float32)); np.save(os.path.join(out, "visual_drop.npy"), drop | kill)
res["junctions"] = dict(length_m=tot, walls=stat, faces_removed=int(kill.sum()), s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
