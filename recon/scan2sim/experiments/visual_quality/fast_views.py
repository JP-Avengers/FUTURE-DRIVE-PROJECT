"""texrecon 사진 준비를 빠르게 — texrecon_run.py prep 의 사진 부분 + norm 을 한 번에. 고르기 · 배율 식은 그대로, 결과 꼴도 같음.
python fast_views.py <작업> <vt 출력(바탕)> <폴더> [--every=3] [--raw-gb=3] [--render=3] [--dec=1] [--seek=60] [--back=5] [--full=<input_map/keyframes/full>]
   --full: 엔진(stray.convert)이 영상을 풀면서 남긴 원래 크기 키프레임(q95, index.json 의 rows = 영상 프레임 번호, 줄 - 1)을 읽음 → 영상을 다시 풀지 않음 (63 s → 수 s)
   → <폴더>/views_n/kf_XXXX.jpg (노출 맞춘 사진, q95) + .cam (prep 과 같은 MVE 형식) + gains.npy (norm 과 같은 배율, kf 번호 순)
   texrecon 은 views_n 으로 돌림. 맞추기 전 사진 views/ 는 만들지 않음. 메쉬는 그대로 texrecon_run.py prep ... --mesh-only.
연구실(키프레임 1999 → 662 장, 2026-12-09): 기준 prep 사진 부분 + norm 559 초(풀기 103 · 고르기 · 쓰기 35 · ① 그려 배율 103 · 다시 읽어 맞춰 쓰기 311) → 46 ~ 49 초, 메모리 최대 5.3 GB.
   고른 kf 662 장 모두 같음(선명도 중앙값 401.6 그대로), .cam 글자까지 같음, 배율 gains.npy 값까지 같음.
   사진은 맞춘 뒤 q95 를 한 번만 거쳐(기준은 두 번), 푼 프레임에 정확히 맞춘 그림과의 차이가 0.51 ~ 0.68 (기준 0.71 ~ 0.86, 8 비트 평균 절대값).
빠르게 한 것:
 · 영상은 한 번만 풂(하드웨어, 한 프로세스 — GPU 가 한계라 --dec=2 도 같았음). 필요한 줄 사이가 --seek 프레임 넘게 떨어지면 건너뜀(기준은 40 묶음마다 새로 열고 차례로 넘김).
   GOP 가 28 프레임이고 키프레임 간격이 약 14 프레임이라 어차피 영상 대부분을 풀어야 함 → 후보 1939 장을 다 풀어 기준과 똑같이 고름(고른 것만 풀어도 약 7 초 줄 뿐).
 · 고른 사진은 메모리에 들고 있다가(--raw-gb 까지는 푼 그대로, 넘으면 무손실 PNG) 배율이 다 나오면 맞춰 q95 로 바로 씀.
 · 노출 맞춤은 8 비트 값마다 미리 계산한 표(LUT) — norm 의 실수 계산과 값이 똑같음(662 장 배율 모두 확인).
 · ① 그리기(배율, norm 과 같은 320×240)는 고르는 대로 다른 프로세스 여럿에서, 풀기와 겹쳐 돌림(우선순위는 풀기보다 낮게).
시험해 보고 버린 것: 자세 · IMU 회전 속도로 고르기(기준과 같은 고르기 59 %, 선명도 손해 평균 8 %),
 키프레임 색 그림(256×192) Laplacian 으로 고르기(77 %, 손해 2.4 %; 위 2 장만 풀어 고르면 96 % · 0.25 %),
 키프레임 색 그림으로 배율 재기(기준과 차이 p50 0.5 % · p99 5 % — 키프레임 그림이 사진 프레임과 한 프레임 어긋난 것이 섞여 있음),
 고른 사진을 q100 JPEG 로 들고 있기(마지막 그림 오차가 기준과 같아짐 → 무손실로)."""
import sys, os, json, time, threading
import numpy as np, cv2
from concurrent.futures import ThreadPoolExecutor
import multiprocessing as mp
VQ = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, VQ); sys.path.insert(0, os.path.join(VQ, "leg_votes"))
PNG = [cv2.IMWRITE_PNG_COMPRESSION, 1, cv2.IMWRITE_PNG_FILTER, cv2.IMWRITE_PNG_FAST_FILTERS]

def s2l(c): return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)                    # vtc.srgb2lin · lin2srgb 와 같음 (vtc 를 부르면 open3d · pxr 까지 읽어 풀기 프로세스가 무거워짐)
def l2s(c): return np.where(c <= 0.0031308, c * 12.92, 1.055 * np.clip(c, 0, None) ** (1 / 2.4) - 0.055)

def lut(k):
    """norm 의 lin2srgb(clip(srgb2lin(사진 / 255) / k)) 를 0 ~ 255 값마다 미리 — k = g / gm (RGB). → cv2.LUT 용 (1, 256, 3) BGR"""
    v = np.arange(256, dtype=np.float32) / 255; lin = s2l(v)[:, None] / np.asarray(k)[None]   # k 의 dtype 그대로(norm 과 같은 반올림)
    return (np.clip(l2s(np.clip(lin, 0, 1)), 0, 1) * 255 + 0.5).astype(np.uint8)[None, :, ::-1].copy()

def cam_text(T, FX, FY, CX, CY):
    """prep 과 같은 MVE .cam (t, R 세계 → 카메라 / 초점 · 비 · 주점, 폭으로 나눔)"""
    R = T[:3, :3]; c = T[:3, 3]; Rw = R.T; t = -Rw @ c
    return " ".join(f"{x:.9g}" for x in np.r_[t, Rw.ravel()]) + "\n" + f"{FX / 1920.0:.9g} 0 0 {FY / FX:.9g} {CX / 1920.0:.9g} {CY / 1440.0:.9g}\n"

class Reader:
    """vtc.read_frames_exact 와 같은 자리 찾기(프레임 시각으로 건너뛰고, 읽은 프레임의 시각을 시각표와 견줘 번호 확인)를 한 장씩 — 줄은 커지는 순서로만 물음.
    다른 점: 건너뛰는 문턱 SEEK(기준 400 — 하지만 기준은 40 묶음마다 새로 열어 건너뜀), 목표 BACK 프레임 앞으로 건너뜀(기준 20). 지나치면 60 프레임 앞에서 다시, 그래도 안 되면 처음부터 차례로(기준과 같음)."""
    def __init__(s, video, ts, SEEK, BACK): s.v, s.ts, s.SEEK, s.BACK, s.i, s.nseek = video, ts, SEEK, BACK, -1, 0; s.cap = s.open()
    def open(s):
        c = cv2.VideoCapture(s.v, cv2.CAP_FFMPEG, [cv2.CAP_PROP_HW_ACCELERATION, cv2.VIDEO_ACCELERATION_ANY]) if os.environ.get("S2S_HWDEC", "1") == "1" else cv2.VideoCapture(s.v)
        return c if c.isOpened() else cv2.VideoCapture(s.v)
    def get(s, r):
        if r < 0 or r >= len(s.ts) or r <= s.i: return None
        for back in (s.BACK, 60, None):
            if back is None: s.cap.release(); s.cap = s.open(); s.i = -1                     # 아래에서 처음부터 차례로 넘김
            elif s.i < 0 or r - s.i > s.SEEK or back != s.BACK: s.cap.set(cv2.CAP_PROP_POS_MSEC, float(s.ts[max(r - back, 0)])); s.i = None; s.nseek += 1
            while True:
                if not s.cap.grab(): break
                if s.i is None: t = s.cap.get(cv2.CAP_PROP_POS_MSEC); lo = max(r - 400, 0); s.i = lo + int(np.argmin(np.abs(s.ts[lo:r + 400] - t)))
                else: s.i += 1
                if s.i >= r: break
            if s.i == r:
                ok, f = s.cap.retrieve(); return f if ok else None
            if s.i is None: s.i = -1; return None                                            # 못 읽음 → 다음 줄은 다시 건너뛰어 찾음
            if s.i < r: return None                                                          # 영상 끝
        return None

class FullReader:
    """엔진이 남긴 keyframes/full/<kid>.jpg (영상 프레임 번호 → 파일) — Reader 와 같은 get(줄). 스레드 여럿이 읽어도 됨 (jpg 디코딩은 GIL 을 놓음)"""
    def __init__(s, d):
        ix = json.load(open(os.path.join(d, "index.json"))); s.m = {r: os.path.join(d, f"{k + 1}.jpg") for k, r in enumerate(ix["rows"]) if r is not None}; s.nseek = 0; s.cap = None
    def get(s, r): return cv2.imread(s.m[r], cv2.IMREAD_COLOR) if r in s.m else None

def dec(w, video, ts, groups, rowof, SEEK, BACK, RAWB, resq, gq, nd, full=None):
    """풀기 프로세스: 묶음마다 후보를 풀어 선명도(480×360 회색 Laplacian 분산 — prep 과 같음)가 가장 큰 한 장을 들고 있음 + 320×240 을 본 프로세스로(배율용).
    들고 있기: RAWB 바이트까지는 푼 그대로, 넘으면 무손실 PNG(한 장 약 2 MB, 담고 푸는 데 CPU 약 0.2 초). 배율(g / gm)이 오면 맞춰 q95 로 씀.
    full 을 주면 영상 대신 엔진이 남긴 원래 크기 키프레임 jpg 를 읽음 (풀기 없음 — 묶음마다 스레드에서 읽음)"""
    cv2.setNumThreads(1); rd = FullReader(full) if full else Reader(video, ts, SEEK, BACK); pool = ThreadPoolExecutor(6); buf = {}; fs = []; t0 = time.time(); lk = threading.Lock(); used = [0]
    if os.name == "nt": import ctypes; ctypes.windll.kernel32.SetThreadPriority(ctypes.windll.kernel32.GetCurrentThread(), 2)   # 풀기 줄이 GPU 를 쉬지 않게 먼저 (THREAD_PRIORITY_HIGHEST) — 안 하면 풀기가 10 ~ 15 % 느려짐
    def pick(fr):                                                                              # 풀기 줄(GPU)은 풀기만 하고, 고르기 · 담기는 스레드에서
        sc = [(float(cv2.Laplacian(cv2.cvtColor(cv2.resize(f, (480, 360), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY), cv2.CV_32F).var()), j, f) for j, f in fr]
        s, j, f = max(sc, key=lambda x: x[:2])                                                 # 같은 값이면 뒤 번호 (prep 의 max((s, j)) 와 같음)
        q = cv2.imdecode(cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 95])[1], cv2.IMREAD_COLOR)   # 배율은 norm 처럼 q95 로 저장했다 읽은 사진에서 잼 → 배율이 norm 과 똑같음
        resq.put(("pick", j, s, cv2.resize(q, (320, 240), interpolation=cv2.INTER_AREA)[:, :, ::-1].copy()))
        with lk: raw = used[0] + f.nbytes <= RAWB; used[0] += f.nbytes if raw else 0
        buf[j] = f if raw else cv2.imencode(".png", f, PNG)[1]
    def load_pick(g):
        fr = [(j, f) for j in g for f in [rd.get(rowof[j])] if f is not None]
        if fr: pick(fr)
    if full:
        fs = [pool.submit(load_pick, g) for g in groups]                                          # jpg 읽기 + 고르기를 통째로 스레드에서
    else:
        for g in groups:
            fr = [(j, f) for j in g for f in [rd.get(rowof[j])] if f is not None]
            if fr: fs.append(pool.submit(pick, fr))
    [f.result() for f in fs]; resq.put(("done", w, dict(seeks=rd.nseek, s=round(time.time() - t0, 1), raw=sum(b.ndim == 3 for b in buf.values()), keep_mb=round(sum(b.nbytes for b in buf.values()) / 1e6))))
    k = gq.get(); rd.cap and rd.cap.release(); pool.shutdown(); pool = ThreadPoolExecutor(os.cpu_count()); t1 = time.time()   # 이때는 ① 그리기도 끝나 CPU 가 다 빔
    def put(j):
        b = buf.pop(j); cv2.imwrite(os.path.join(nd, f"kf_{j:04d}.jpg"), cv2.LUT(b if b.ndim == 3 else cv2.imdecode(b, cv2.IMREAD_COLOR), lut(k[j])), [cv2.IMWRITE_JPEG_QUALITY, 95])
    list(pool.map(put, sorted(buf))); resq.put(("written", w, round(time.time() - t1, 1)))

_SC = None
def r_init(job, out):
    global _SC
    import psutil; psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS if os.name == "nt" else 10)   # 풀기보다 뒤로
    import cmpv; _SC = cmpv.scenes(job, out)[2]; _SC.view(np.eye(4), (1920, 1440, 1000.0, 1000.0, 960.0, 720.0), (8, 6))   # 광선 구조(BVH)를 미리 만듦

def r_gain(j, txt, sm):
    """norm 과 같은 식: .cam 에서 자세를 읽어 ① 을 320×240 으로 그리고, 사진(sm, 320×240 RGB)과 선형 빛의 비(채널마다)의 중앙값"""
    import vtc
    l = txt.split(); t = np.array(l[:3], float); Rw = np.array(l[3:12], float).reshape(3, 3); fl, pa, ppx, ppy = float(l[12]), float(l[15]), float(l[16]), float(l[17])
    T = np.eye(4); T[:3, :3] = Rw.T; T[:3, 3] = -Rw.T @ t; W, H = 320, 240; K = (1920, 1440, fl * 1920, fl * 1920 * pa, ppx * 1920, ppy * 1440)
    im, hit, _ = _SC.view(T, K, (W, H))
    a, b = vtc.srgb2lin(sm.astype(np.float32) / 255), vtc.srgb2lin(np.clip(im.astype(np.float32) / (255 if im.dtype == np.uint8 else 1), 0, 1))
    ok = hit & (a.max(-1) < 0.9) & (b.max(-1) < 0.9) & (a.min(-1) > 0.01) & (b.min(-1) > 0.01)
    g = np.exp(np.median(np.log(a[ok] / b[ok]), 0)) if ok.sum() > 2000 else np.ones(3)
    return j, np.clip(g, 0.4, 2.5)

def main():
    a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, out, d = a[:3]
    opt = lambda k, v: type(v)(next((x.split("=", 1)[1] for x in sys.argv if x.startswith(f"--{k}=")), v))
    EV, DEC, NR, SEEK, BACK, RAWGB, FULL = opt("every", 3), opt("dec", 1), opt("render", 3), opt("seek", 60), opt("back", 5), opt("raw-gb", 3.0), opt("full", "")
    if FULL and not os.path.exists(os.path.join(FULL, "index.json")): raise SystemExit(f"--full 폴더에 index.json 이 없음: {FULL}")
    T0 = time.time(); TM = {}; nd = os.path.join(d, "views_n"); os.makedirs(nd, exist_ok=True); ctx = mp.get_context("spawn")
    rp = ctx.Pool(NR, initializer=r_init, initargs=(job, out))                               # ① 장면은 카메라 읽는 동안 미리
    import vtc, views
    cam = vtc.cameras(job); rows = np.asarray(cam["row"]).astype(int); KW = cam["K"]; FX, FY, CX, CY = np.array(KW[2:]) * (1920.0 / KW[0]); N = len(rows)
    yp = os.path.join(job, "yolo_masks.npz"); person = set()
    if os.path.exists(yp):
        y = np.load(yp); pm = np.unpackbits(y["person"], axis=-1); person = {int(j) for j, m in zip(y["j"], pm) if m.any()}
    groups = [[j for j in range(g, min(g + EV, N)) if j not in person] for g in range(0, N, EV)]; groups = [g for g in groups if g]   # prep 과 같음: 사람 찍힌 키프레임은 뺌
    rowof = {j: int(rows[j]) + views.VSHIFT for g in groups for j in g}; ts = vtc.frame_times(cam["video"]); TM["cameras"] = time.time() - T0
    span = np.array([rowof[g[-1]] for g in groups], float); cut = np.searchsorted(span, np.linspace(span[0], span[-1], DEC + 1)[1:-1]); parts = np.split(np.arange(len(groups)), cut)   # 영상 길이로 고르게 나눔
    resq = ctx.Queue(); gqs = [ctx.Queue() for _ in parts]
    ps = [ctx.Process(target=dec, args=(w, cam["video"], ts, [groups[i] for i in p], rowof, SEEK, BACK, RAWGB * 1e9 / len(parts), resq, gqs[w], nd, FULL or None)) for w, p in enumerate(parts)]; [p.start() for p in ps]
    import psutil, queue; me = psutil.Process(); peak = [0]
    def get():                                                                                 # 풀기 프로세스가 죽으면 기다리지 않고 멈춤 + 메모리(본 + 자식 프로세스 합) 최대값
        while True:
            try: peak[0] = max(peak[0], sum(p.memory_info().rss for p in [me] + me.children(recursive=True)))
            except psutil.Error: pass
            try: return resq.get(timeout=2)
            except queue.Empty:
                if any(p.exitcode not in (None, 0) for p in ps): raise SystemExit("풀기 프로세스 오류")
    rj, sharp, info, done = [], {}, [], 0
    while done < len(ps):
        m = get()
        if m[0] == "pick": sharp[m[1]] = m[2]; rj.append(rp.apply_async(r_gain, (m[1], cam_text(cam["T"][m[1]], FX, FY, CX, CY), m[3])))
        elif m[0] == "done": done += 1; info.append(m[2])
    TM["decode_pick"] = time.time() - T0 - TM["cameras"]; t1 = time.time()
    G = dict(r.get() for r in rj); rp.close(); TM["gain_wait"] = time.time() - t1; t2 = time.time()
    js = sorted(G); gains = np.array([G[j] for j in js]); gm = np.median(gains, 0)              # norm 과 같음: 가운데 사진의 밝기에 맞춤
    for j in js:
        with open(os.path.join(nd, f"kf_{j:04d}.cam"), "w") as fp: fp.write(cam_text(cam["T"][j], FX, FY, CX, CY))
    k = {j: G[j] / gm for j in js}; [q.put(k) for q in gqs]; wt = []
    while len(wt) < len(ps):
        m = get()
        if m[0] == "written": wt.append(m[2])
    [p.join() for p in ps]; np.save(os.path.join(nd, "gains.npy"), gains); TM["write"] = time.time() - t2; TM["total"] = time.time() - T0
    print(json.dumps(dict(views=len(js), skipped_person=len(person), sharp_median=round(float(np.median([sharp[j] for j in js])), 1), gain_pct=np.percentile(gains.mean(1), [5, 50, 95]).round(3).tolist(),
                          sec={k_: round(v, 1) for k_, v in TM.items()}, decoders=info, write_s=wt, peak_mem_gb=round(peak[0] / 1e9, 2))), flush=True)

if __name__ == "__main__":
    main()
