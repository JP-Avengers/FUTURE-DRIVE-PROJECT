"""영상에서 키프레임 N 장만 꺼내는 방식 비교 — 전부 차례로(CPU) · 하드웨어 디코딩 · 구간(청크)을 나눠 프로세스 여러 개.
python decode_test.py <rgb.mp4> [--n=1999] [--procs=1,2,4]
HEVC 는 건너뛰어 읽으면(seek) 앞 기준 프레임부터 다시 풀어서, 키프레임이 20 ~ 40 장마다 하나면 차례로 읽는 것과 비용이 같음 → 비교하지 않음"""
import cv2, time, sys, numpy as np
from concurrent.futures import ProcessPoolExecutor
V = sys.argv[1]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)

def chunk(a):
    lo, hi, hw, keep = a
    cap = cv2.VideoCapture(V, cv2.CAP_FFMPEG, [cv2.CAP_PROP_HW_ACCELERATION, cv2.VIDEO_ACCELERATION_ANY] if hw else [])
    cap.set(cv2.CAP_PROP_POS_FRAMES, lo); i = int(cap.get(cv2.CAP_PROP_POS_FRAMES)); n = got = 0
    while i < hi and cap.grab():
        if i in keep:
            ok, f = cap.retrieve(); got += ok
        i += 1; n += 1
    return n, got

if __name__ == "__main__":
    total = int(cv2.VideoCapture(V).get(cv2.CAP_PROP_FRAME_COUNT)); N = int(opt("n", 1999))
    keep = set(np.sort(np.random.RandomState(0).choice(total, N, replace=False)).tolist())
    for P in [int(p) for p in opt("procs", "1,2,4").split(",")]:
        for hw in (False, True):
            t = time.time(); b = np.linspace(0, total, P + 1).astype(int)
            with ProcessPoolExecutor(P) as ex: r = list(ex.map(chunk, [(int(b[k]), int(b[k + 1]), hw, keep) for k in range(P)]))
            print(f"프로세스 {P} · {'HW' if hw else 'CPU'}: {sum(x[0] for x in r)}장 풀고 {sum(x[1] for x in r)}장 꺼냄 — {time.time() - t:.1f} s", flush=True)
