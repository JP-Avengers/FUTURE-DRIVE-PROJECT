"""잼: 가는 물체(다리 · 기둥)의 색이 틀리게 나오는 까닭이 영상 프레임 밀림인가.
python thin_color.py <작업> <출력.json> [장수=200]
방법: 깊이에서 '가는 띠'(boards/vt_posts.py 와 같은 정의)를 찾고, 그 띠의 색과 양옆 배경의 색이 얼마나 다른지(대비)를 세 그림에서 잼:
 엔진이 저장한 키프레임 색 그림(메쉬 색의 재료) · 영상의 r 번째 프레임 · r−2 번째 프레임(one_frame/RESULT.md 에서 깊이와 맞는 것으로 나온 프레임).
 띠의 색이 배경과 같게 나오면(대비가 작으면) 그 그림에서는 가는 물체가 깊이 자리에 없다는 뜻 = 메쉬의 다리에 배경 색이 입혀짐."""
import sys, os, json, csv
here = os.path.dirname(os.path.abspath(__file__)); job, outp = sys.argv[1], sys.argv[2]; NK = int(sys.argv[3]) if len(sys.argv) > 3 else 200; argv = sys.argv; sys.argv = [argv[0], job, "", "", "--dry"]
exec(open(os.path.join(here, "..", "boards", "vt_posts.py"), encoding="utf-8").read().split("# 1) 가는 띠를 모두 모음")[0].replace("os.path.dirname(os.path.abspath(__file__))", "os.path.join(here, '..', 'boards')"))
import vt
od = np.array([[float(x) for x in r[:13]] for r in list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]]); q = od[:, 5:9]; ang = 2 * np.arccos(np.abs((q[1:] * q[:-1]).sum(1)).clip(0, 1)) / np.maximum(np.diff(od[:, 0]), 1e-4); ang = np.degrees(np.r_[ang, ang[-1]][cam["row"]])
KI = np.arange(N); people = (KI < 150) | ((KI > 1440) & (KI < 1460)) | ((KI > 1720) & (KI < 1785)) | ((KI > 1910) & (KI < 1930)); ks = [int(k) for k in np.flatnonzero(~people & (cam["row"] > 4))]; ks = ks[::max(1, len(ks) // NK)][:NK]
fr = vt.read_frames(cam["video"], [cam["row"][k] + o for k in ks for o in (-2, 0)]); rows = []
for k in ks:
    r = int(cam["row"][k])
    if r not in fr or r - 2 not in fr: continue
    D = vtc.read_depth(cam["depth"][k]); (j, i0, i1, z, wid), _ = thin_runs(D); ok = (i0 >= 7) & (i1 < w - 7)
    if not ok.any(): continue
    imgs = [cv2.imread(cam["color"][k])[:, :, ::-1].astype(np.float32)] + [cv2.resize(fr[r + o], (w, h), interpolation=cv2.INTER_AREA).astype(np.float32) for o in (0, -2)]
    for a, b, c in zip(j[ok], i0[ok], i1[ok]):
        con = []
        for im in imgs: ctr = im[a, b:c + 1].mean(0); side = (im[a, b - 6:b - 2].mean(0) + im[a, c + 3:c + 7].mean(0)) / 2; con.append(float(np.linalg.norm(ctr - side)))
        rows.append((k, float(ang[k]), *con))
R = np.array(rows); use = R[:, 2:].max(1) >= 30; U = R[use]; res = dict(keyframes=len(ks), thin_runs=len(R), runs_with_contrast=int(use.sum()), mean_contrast=dict(engine_color=round(float(U[:, 2].mean()), 1), video_r=round(float(U[:, 3].mean()), 1), video_r_minus2=round(float(U[:, 4].mean()), 1)),
           engine_below_half_of_minus2=round(float((U[:, 2] < 0.5 * U[:, 4]).mean()), 3), by_speed={})
for lo, hi in ((0, 10), (10, 30), (30, 999)):
    m = (U[:, 1] >= lo) & (U[:, 1] < hi)
    if m.sum() > 30: res["by_speed"][f"{lo}-{hi} deg/s"] = dict(runs=int(m.sum()), engine_color=round(float(U[m, 2].mean()), 1), video_r=round(float(U[m, 3].mean()), 1), video_r_minus2=round(float(U[m, 4].mean()), 1))
json.dump(res, open(outp, "w", encoding="utf-8"), ensure_ascii=False, indent=1); print(json.dumps(res, ensure_ascii=False))
