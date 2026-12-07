"""남아 있는 원래 메쉬의 작은 구멍 메우기 (의자 앉는 면 · 등받이처럼 깊이가 안 잡혀 뚫린 자리).
python vt_holes.py <작업> <vt 출력(바탕)> <새 출력> [--diam=0.2]
방법은 small_hole_fill.fill_small 그대로: 닫힌 작은 구멍 테두리(지름 20 cm · 넓이 0.05 m² 아래, 크게 휘지 않은 것)를 삼각형으로 막고, 색은 테두리 정점의 색을 이어 받음.
파편 지우기(vt_debris.py) 뒤에 돌린다 — 조각을 지우면 구멍 테두리가 달라지므로. 결과는 정점 색 메쉬 extra_NNN.npz 로 더함."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, vtc, small_hole_fill
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DIAM = float(next((a[7:] for a in sys.argv if a.startswith("--diam=")), 0.2)); t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; drop = np.load(os.path.join(src, "visual_drop.npy"))
pv, pf, pc, st = small_hole_fill.fill_small(V, F[~drop], C, max_diam_m=DIAM)
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
if len(pf): np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.asarray(pv, np.float32), f=np.asarray(pf, np.int64), c=np.asarray(pc, np.float32))
res["holes"] = dict(st, s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float); print("구멍 메움:", res["holes"])
