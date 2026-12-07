"""잼: 키프레임의 깊이(= 자세와 같은 순간)에 맞는 영상 프레임은 몇 번째인가 (같은 줄 r 인가, 한 줄 앞 r−1 인가, 뒤 r+1 인가).
python shift_test.py <작업> <출력.json> [장수=150] [앞으로 몇 프레임까지=2]
방법: 카메라가 빨리 돌던 키프레임을 골라(한 프레임 차이가 화소로 크게 보임), 깊이가 끊기는 자리(물체 윤곽)에 사진의 밝기 변화가 얼마나 모여 있는지를 r−2 ~ r+2 프레임에서 잼(넷째 인자로 앞쪽 범위를 넓힘).
 깊이 윤곽 = 옆 화소와 깊이가 8 % 넘게 다르거나, 깊이가 빈 곳과 맞닿은 화소.
 윤곽 점수 = 깊이 윤곽 화소에서의 사진 기울기 평균 ÷ 사진 전체의 기울기 평균. 가장 높은 프레임이 그 깊이와 같은 순간.
덤: 엔진이 저장한 키프레임 색 그림이 다섯 가운데 어느 프레임과 같은지도 셈."""
import sys, os, json, csv
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt
job, outp = sys.argv[1], sys.argv[2]; NK = int(sys.argv[3]) if len(sys.argv) > 3 else 150; cam = vtc.cameras(job); N = len(cam["T"]); w, h = int(cam["K"][0]), int(cam["K"][1])
od = np.array([[float(x) for x in r[:13]] for r in list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]]); q = od[:, 5:9]
ang = 2 * np.arccos(np.abs((q[1:] * q[:-1]).sum(1)).clip(0, 1)) / np.maximum(np.diff(od[:, 0]), 1e-4); ang = np.r_[ang, ang[-1]][cam["row"]]; KI = np.arange(N)
people = (KI < 150) | ((KI > 1440) & (KI < 1460)) | ((KI > 1720) & (KI < 1785)) | ((KI > 1910) & (KI < 1930)); ok = ~people & (cam["row"] > 12) & (cam["row"] < len(od) - 3); ks = []
for k in np.argsort(-np.where(ok, ang, -1)):
    if all(abs(int(k) - k2) > 4 for k2 in ks): ks.append(int(k))
    if len(ks) == NK: break
OFFS = tuple(range(-int(sys.argv[4]) if len(sys.argv) > 4 else -2, 3)); fr = vt.read_frames(cam["video"], [cam["row"][k] + o for k in ks for o in OFFS]); rows = []
def grad(img):
    g = cv2.cvtColor(cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2GRAY).astype(np.float32); return np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))
for k in ks:
    D = vtc.read_depth(cam["depth"][k]); val = D > 0.2; gx = np.abs(np.diff(D, axis=1, prepend=D[:, :1])); gy = np.abs(np.diff(D, axis=0, prepend=D[:1])); E = (np.maximum(gx, gy) > 0.08 * np.maximum(D, 0.3)) & val
    E[:, 1:] &= val[:, :-1]; E[1:] &= val[:-1]; E |= val & cv2.dilate((~val).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)       # 엔진 깊이는 윤곽 둘레가 비어 있는 일이 많음 → 빈 곳과 맞닿은 화소도 윤곽
    E[:6] = E[-6:] = False; E[:, :6] = E[:, -6:] = False
    if E.sum() < 150 or any(int(cam["row"][k]) + o not in fr for o in OFFS): continue
    small = cv2.imread(cam["color"][k])[:, :, ::-1].astype(np.float32); sc, same = [], []
    for o in OFFS:
        f = fr[int(cam["row"][k]) + o]; G = grad(f); sc.append(float(G[E].mean() / max(G.mean(), 1e-6))); same.append(float(np.abs(cv2.resize(f, (small.shape[1], small.shape[0]), interpolation=cv2.INTER_AREA).astype(np.float32) - small).mean()))
    rows.append(dict(k=k, ang=float(ang[k]), score=sc, best=OFFS[int(np.argmax(sc))], engine_frame=OFFS[int(np.argmin(same))]))
S_ = np.array([r["score"] for r in rows]); best = np.array([r["best"] for r in rows]); eng = np.array([r["engine_frame"] for r in rows])
res = dict(keyframes=len(rows), ang_speed_deg_s=[round(float(np.degrees(min(r["ang"] for r in rows))), 1), round(float(np.degrees(max(r["ang"] for r in rows))), 1)], offsets=list(OFFS),
           mean_score=np.round(S_.mean(0), 3).tolist(), wins={str(o): int((best == o).sum()) for o in OFFS}, engine_color_is={str(o): int((eng == o).sum()) for o in OFFS},
           paired_gain_minus1_over_0=dict(mean=round(float((S_[:, OFFS.index(-1)] - S_[:, OFFS.index(0)]).mean()), 4), frac_positive=round(float((S_[:, OFFS.index(-1)] > S_[:, OFFS.index(0)]).mean()), 3)), rows=rows)
json.dump(res, open(outp, "w", encoding="utf-8"), ensure_ascii=False, indent=1); print(json.dumps({k_: v_ for k_, v_ in res.items() if k_ != "rows"}, ensure_ascii=False))
