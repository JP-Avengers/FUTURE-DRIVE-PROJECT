"""작은 조각(파편) 지우기: 남아 있는 원래 메쉬를 이어진 덩어리로 나눠, 넓이가 작은 덩어리를 지움.
python vt_debris.py <작업> <vt 출력(바탕)> <새 출력> [--area=0.03] [--dry]
까닭: 책상 · 의자가 촘촘한 방(강의실)은 가는 다리가 토막토막 끊겨 수천 개의 작은 조각으로 남는다 — 사용자: "폭발 파편마냥 파편이 너무 많다".
 깊이 원본으로 가려내는 방식(floaters/ 실험)은 조심스러워 0.3 % 만 지웠다. 여기서는 보기 좋게 하는 쪽으로, 넓이만으로 지운다.
잃는 것: 끊겨 있던 의자 · 책상 다리의 토막도 같이 사라진다(다리가 덜 보이게 됨). 넓이 기준을 키울수록 더 많이 사라진다 — 결과의 표를 볼 것."""
import sys, os, json, shutil, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, open3d as o3d, vtc, vt
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; AREA = float(next((a[7:] for a in sys.argv if a.startswith("--area=")), 0.03)); DRY = "--dry" in sys.argv; t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); keep = np.flatnonzero(~drop)
m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F[keep])); cl, cn, ca = m.cluster_connected_triangles(); cl, ca = np.asarray(cl), np.asarray(ca)
tot = float(ca.sum()); table = []
for a_ in (0.005, 0.01, 0.02, 0.03, 0.05, 0.1): sm = ca < a_; table.append((a_, int(sm.sum()), round(float(ca[sm].sum()), 2), round(100 * float(ca[sm].sum()) / tot, 2)))
print(f"남아 있는 원래 메쉬: 덩어리 {len(ca)}개 · 넓이 {tot:.1f} m² · 가장 큰 덩어리 {ca.max():.1f} m²"); print("넓이 기준(m²) → 그보다 작은 덩어리 수 · 그 넓이 합(m²) · 전체의 %:", table)
if DRY: sys.exit()
kill = np.zeros(len(F), bool); kill[keep[ca[cl] < AREA]] = True
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); np.save(os.path.join(out, "visual_drop.npy"), drop | kill)
res["debris"] = dict(area_m2=AREA, components=int((ca < AREA).sum()), faces=int(kill.sum()), removed_m2=round(float(ar[kill].sum()), 2), s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float); print("지움:", res["debris"])
