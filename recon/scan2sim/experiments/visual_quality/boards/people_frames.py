"""사람(움직이는 것)이 찍힌 키프레임 구간을 깊이만으로 찾음. 사진 · 얼굴 인식 없이.
python people_frames.py <작업> <출력.json> [--thr=0.08]
방법: 키프레임의 깊이 점마다, 8초 넘게 떨어진 다른 키프레임들이 그 자리를 '뚫고' 뒤를 봤는지 셈(15 cm 넘게 뒤). 여러 번 뚫렸고 맞은 적은 드물면 그 점은 잠깐 있다 사라진 것 = 움직이는 것.
 그런 점이 화면의 thr 넘게 있는 키프레임 = 사람이 찍힌 장. 앞뒤 10장을 붙여 구간으로 묶음. (다른 스크립트의 --people=처음-끝,처음-끝 에 그대로 넣는 꼴로도 적음)"""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, vtc
job, outp = sys.argv[1], sys.argv[2]; THR = float(next((a[6:] for a in sys.argv if a.startswith("--thr=")), 0.08)); cam = vtc.cameras(job); T = cam["T"]; tt = np.asarray(cam["t"]); N = len(T); w, h, fx, fy, cx, cy = cam["K"]; w, h = int(w), int(h)
D = np.stack([vtc.read_depth(p).astype(np.float16) for p in cam["depth"]]); uu, vv = np.meshgrid(np.arange(6, w - 6, 12), np.arange(6, h - 6, 12)); uu, vv = uu.ravel(), vv.ravel(); C = T[:, :3, 3]; score = np.zeros(N); nused = np.zeros(N, int)
for k in range(N):
    z = D[k][vv, uu].astype(np.float32); ok = (z > 0.3) & (z < 4.0)
    if ok.sum() < 30: continue
    P = np.stack([(uu[ok] - cx) / fx * z[ok], (vv[ok] - cy) / fy * z[ok], z[ok]], 1) @ T[k][:3, :3].T + T[k][:3, 3]; refs = np.flatnonzero((np.abs(tt - tt[k]) > 8.0) & (np.linalg.norm(C - C[k], axis=1) < 3.5)); refs = refs[::max(1, len(refs) // 40)]
    th = np.zeros(len(P), np.int32); ht = np.zeros(len(P), np.int32)
    for j in refs:
        Xc = (P - T[j][:3, 3]) @ T[j][:3, :3]; zz = Xc[:, 2]; m = zz > 0.3; u = np.round(Xc[:, 0] / np.where(m, zz, 1) * fx + cx).astype(int); v = np.round(Xc[:, 1] / np.where(m, zz, 1) * fy + cy).astype(int); m &= (u >= 2) & (u < w - 2) & (v >= 2) & (v < h - 2)
        if not m.any(): continue
        i = np.flatnonzero(m); d = np.minimum.reduce([D[j][v[i] + a, u[i] + b] for a, b in ((0, 0), (0, 2), (0, -2), (2, 0), (-2, 0))]).astype(np.float32); th[i] += (d > 0.2) & (d > zz[i] + 0.15); ht[i] += (d > 0.2) & (np.abs(D[j][v[i], u[i]].astype(np.float32) - zz[i]) < 0.05)
    seen = (th + ht) >= 3
    if seen.sum() >= 20: score[k] = float(((th >= 3) & (th > 3 * ht) & seen).sum() / seen.sum()); nused[k] = int(seen.sum())
hot = score > THR; idx = np.flatnonzero(hot); ranges = []
for i in idx:
    if ranges and i - ranges[-1][1] <= 20: ranges[-1][1] = int(i)
    else: ranges.append([int(i), int(i)])
ranges = [[max(0, a - 10), min(N - 1, b + 10)] for a, b in ranges if b - a >= 2 or score[a:b + 1].max() > 2 * THR]
res = dict(keyframes=N, thr=THR, hot_frames=int(hot.sum()), ranges=ranges, arg=",".join(f"{a}-{b}" for a, b in ranges) or "0-0", score_p50_p90_p99=[round(float(x), 3) for x in np.percentile(score, [50, 90, 99])])
json.dump(dict(res, score=[round(float(x), 3) for x in score]), open(outp, "w", encoding="utf-8")); print(json.dumps(res, ensure_ascii=False))
