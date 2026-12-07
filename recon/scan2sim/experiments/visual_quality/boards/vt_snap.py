"""남아 있는 원래 메쉬를 벽 · 바닥 · 천장 평면에 붙여 평평하게: 평면 가까이에 있고 그 평면과 나란한 면의 정점을 평면 위로 옮김 (면을 새로 만들지 않으므로 이음매 · 톱니가 없음).
python vt_snap.py <작업> <vt 출력(바탕)> <새 출력> [--full=0.03] [--reach=0.06]
까닭: 판(사진 입힌 평면)은 가구가 가린 자리에는 놓이지 않아, 벽 아래쪽 · 가구 밑 바닥은 울퉁불퉁한 원래 면으로 남는다(연구실의 벽 판은 가운데값으로 바닥에서 1 m 떠서 끝남).
 사용자: "바닥과 벽이 맞닿는 모서리 후처리가 필요" · "로봇 시점(낮은 눈높이)에서 일그러짐 · 계단 · 톱니가 없어야".
방법: 평면 = vt.find_planes(방 전체의 넓은 평면 + 벽 조각 평면). 정점마다 가장 가까운 '나란한' 평면(정점 법선 · 평면 법선 > 0.5)을 골라,
 평면에서 full 안이면 평면 위로 다 옮기고 reach 까지는 서서히 덜 옮김(경계에 턱이 생기지 않게). 그 뒤 한 번 더 — 벽과 바닥에 다 가까운 정점은 두 평면에 차례로 붙어 모서리 선 위에 놓임.
 바닥은 낮은 물건(의자 받침 · 선)의 윗면이 눌리지 않게 full 을 넘는 것은 옮기지 않음. 옮긴 면은 판보다 3 mm 뒤에 둠(판과 겹쳐 어른거리지 않게).
결과: visual_points.npy (옮긴 정점 — cmpv · export_glb 가 있으면 이것을 씀). 색 · 면 번호는 그대로."""
import sys, os, json, shutil, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
os.environ.setdefault("S2S_LOCAL_PLANES", "2")
import numpy as np, vtc, vt
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); FULL, REACH = opt("full", 0.03), opt("reach", 0.06); t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; V = V.astype(np.float64); c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); planes, th = vt.find_planes(c, n, ar, lambda s: None)
vn = np.zeros_like(V); [np.add.at(vn, F[:, k], n * ar[:, None]) for k in range(3)]; vn /= np.linalg.norm(vn, axis=1, keepdims=True) + 1e-12
used = np.zeros(len(V), bool); used[np.unique(F[~drop])] = True; P = V.copy(); moved = np.zeros(len(V)); PN = np.array([p["n"] for p in planes]); PD = np.array([p["d"] for p in planes]); HZ = np.array([p["kind"] == "horiz" for p in planes])
for it in range(2):
    best = np.full(len(V), np.inf); bi = np.full(len(V), -1)
    for j in range(len(planes)):
        off = P @ PN[j] - PD[j]; ok = used & (vn @ PN[j] > 0.5) & (np.abs(off) < (FULL if HZ[j] else REACH)) & (np.abs(off) < np.abs(best)); best[ok] = off[ok]; bi[ok] = j
    m = bi >= 0; w = np.clip((REACH - np.abs(best[m])) / max(REACH - FULL, 1e-6), 0, 1); w = np.where(HZ[bi[m]], 1.0, w); tgt = vt.OFF - 0.003                # 판(평면 + OFF)보다 3 mm 뒤
    d = -(best[m] - tgt) * w; P[m] += PN[bi[m]] * d[:, None]; moved[m] += np.abs(d)
mv = moved > 1e-4; print(f"평면 {len(planes)}개 · 쓰이는 정점 {int(used.sum())} 가운데 옮긴 것 {int(mv.sum())} ({100 * mv.sum() / max(used.sum(), 1):.0f} %) · 옮긴 거리 cm (가운데값 / 90 % / 최대) {np.round(np.percentile(moved[mv] * 100, [50, 90, 100]), 1).tolist()} · {time.time() - t0:.0f}초")
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); np.save(os.path.join(out, "visual_points.npy"), P.astype(np.float32)); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
res["snap"] = dict(planes=len(planes), moved_vertices=int(mv.sum()), moved_pct=round(100 * float(mv.sum()) / max(int(used.sum()), 1), 1), median_cm=round(float(np.median(moved[mv]) * 100), 2), s=round(time.time() - t0, 1)); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
