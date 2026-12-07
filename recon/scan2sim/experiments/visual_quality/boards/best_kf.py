"""어떤 자리(가운데 · 면의 방향)를 가장 잘 본 키프레임 번호를 고름: 실제 사진과 견줄 그림(cmp_ko.py)에 쓸 것.
python best_kf.py <작업> <vt 출력> <result.json 의 목록 이름(예: partitions · desk_panels)> [--n=2] [--first=8]     → 쉼표로 이은 번호 (--first: 목록의 앞 몇 개만)
자리마다 0.8 ~ 2.8 m 떨어져 화면 가운데에 담고 면을 정면에 가깝게 본 것 n 장(서로 60 프레임 넘게 떨어진 것, 앞뒤 양쪽에서)."""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, vtc
job, out, key = sys.argv[1:4]; N = int(next((a[4:] for a in sys.argv if a.startswith("--n=")), 2)); T = vtc.cameras(job)["T"]; r = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); items = r[key]["stretches"] if isinstance(r[key], dict) else r[key]; items = items[:int(next((a[8:] for a in sys.argv if a.startswith("--first=")), len(items)))]; ks = []
for p in items:
    c, nn = np.array(p["center"]), np.array(p["normal"]); sc = []
    for k in range(0, len(T), 3):
        d = c - T[k][:3, 3]; L = np.linalg.norm(d)
        if 0.8 < L < 2.8: sc.append((float(d @ T[k][:3, 2]) / L * abs(float(d @ nn)) / L, k, float(np.sign(d @ nn))))
    sc.sort(reverse=True); got = []
    for s_, k, sg in sc:
        if all(abs(k - o[0]) > 60 for o in got) and (len(got) == 0 or sg != got[0][1] or len(got) >= 2): got.append((k, sg))
        if len(got) == N: break
    ks += [k for k, _ in got]
print(",".join(str(k) for k in dict.fromkeys(ks)))
