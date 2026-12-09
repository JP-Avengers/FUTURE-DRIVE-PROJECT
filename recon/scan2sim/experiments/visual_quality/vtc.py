"""시험용 공통: 작업 폴더 읽기 · 카메라 자세(씬 좌표) · 광선 그리기. 저장소 밖 시험 코드."""
import os, sys, json, glob, math, csv
import numpy as np, open3d as o3d, cv2
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))        # recon/
sys.path.insert(0, REPO)
from pxr import Usd, UsdGeom, UsdPhysics

def lin2srgb(c): return np.where(c <= 0.0031308, c * 12.92, 1.055 * np.clip(c, 0, None) ** (1 / 2.4) - 0.055)
def srgb2lin(c): return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)

def usd_path(job):
    return glob.glob(os.path.join(job, "bundle", "usd", "*_mesh.usdc"))[0]

def read_prims(usd):
    """→ {이름: (v float32, f int, 색 sRGB 0~1 정점마다)} — 메쉬 prim 전부 (Collision · Boundary 포함)"""
    st = Usd.Stage.Open(usd); G = {}
    for p in st.Traverse():
        if not p.IsA(UsdGeom.Mesh): continue
        m = UsdGeom.Mesh(p); v = np.array(m.GetPointsAttr().Get(), np.float32)
        f = np.array(m.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
        dc = UsdGeom.PrimvarsAPI(p).GetPrimvar("displayColor"); c = None
        if dc and dc.Get() is not None:
            c = np.array(dc.Get(), np.float32)
            c = c if len(c) == len(v) else np.tile(c[:1], (len(v), 1))
            c = lin2srgb(c).astype(np.float32)
        G[p.GetName()] = (v, f, c)
    return G

def color_focal():
    """시험용: 색 사진의 초점 거리 배율 (환경 변수 S2S_COLOR_FOCAL, 기본 1.0 = 기록값 그대로).
    연구실 촬영에서 색 사진은 기록된 내부 값보다 초점 거리가 약 2.86 % 큰 것처럼 찍혀 있었다(pose_photo/RESULT.md 2장 — 바닥 사진 쌍 어긋남 4.88 → 2.88 cm).
    깊이(256×192)는 기록값일 때 가장 잘 맞으므로 **사진을 찾아 읽을 때만** 이 배율을 씀. 주점(cx, cy)은 그대로. 다른 촬영에서도 같은 값인지는 재지 않았음."""
    return float(os.environ.get("S2S_COLOR_FOCAL", "1.0"))

def color_K(K):
    """사진을 찾을 때 쓸 내부 값: (fx, fy, cx, cy) 또는 (w, h, fx, fy, cx, cy) 의 fx · fy 에만 color_focal() 을 곱함. 여러 줄(프레임마다)도 됨"""
    K = np.array(K, np.float64); s = color_focal(); i = 0 if K.shape[-1] == 4 else 2
    K[..., i:i + 2] *= s
    return K

def cameras(job):
    """키프레임마다 씬 좌표 자세 (카메라 광학 → 씬), 시각, id, 깊이·색 경로, K(깊이 크기), 영상 줄 번호.
    Kc: K 와 같은 크기(256×192 키프레임 색 그림)지만 사진을 찾을 때 쓰는 내부 값 (color_K — 기본은 K 와 같음). 깊이를 읽을 때는 언제나 K."""
    from scan2sim import stray_mesh, stray_quality, stray_fix
    mp, bd = os.path.join(job, "input_map"), os.path.join(job, "build")
    fr = stray_mesh.read_map(mp)
    info, _ = stray_quality._pose_fix(mp, bd)
    P = stray_fix.apply_fix(fr["times"], fr["poses"], info) if info else fr["poses"]
    ov = os.path.join(job, "poses_override.npy")                 # 따로 바로잡은 자세 (맵 좌표, 키프레임 순서) 가 있으면 그것을 씀
    if os.path.exists(ov): P = np.load(ov)
    T = np.array(json.load(open(os.path.join(bd, "transform.json"), encoding="utf-8"))["T_input_to_scene"])
    P = np.einsum("ij,njk->nik", T, P)
    w, h, fx, fy, cx, cy = fr["intrinsic"]
    src = [d for d in glob.glob(os.path.join(mp, "_unzip", "*")) if os.path.isdir(d)]
    src = [d for d in src if os.path.exists(os.path.join(d, "odometry.csv"))] or \
          [os.path.dirname(p) for p in glob.glob(os.path.join(mp, "_unzip", "**", "odometry.csv"), recursive=True)]
    src = src[0]
    od = np.array([[float(r[0])] for r in list(csv.reader(open(os.path.join(src, "odometry.csv"))))[1:]])[:, 0]
    # 시각이 가장 가까운 줄 (긴 촬영은 searchsorted — 예전에는 '같거나 큰 첫 줄'이라 소수점 반올림에 따라 45 % 가 한 줄 뒤(i+1)로 잡혔음, 2026-12-10 고침)
    k = np.clip(np.searchsorted(od, fr["times"]), 1, len(od) - 1)
    row = np.where(np.abs(od[k - 1] - fr["times"]) <= np.abs(od[k] - fr["times"]), k - 1, k)
    row = np.clip(row + int(os.environ.get("S2S_FRAME_SHIFT", "0")), 0, len(od) - 1)       # 시험용: 영상이 자세 · 깊이보다 늦음 (one_frame/RESULT.md) → -1 · -2 로 당겨 볼 수 있음. 기본 0 = 지금까지와 같음
    return dict(T=P, t=fr["times"], ids=fr["ids"], color=fr["color"], depth=fr["depth"], K=(w, h, fx, fy, cx, cy), Kc=tuple(float(x) for x in color_K((w, h, fx, fy, cx, cy))), row=row,
                video=os.path.join(src, "rgb.mp4"), src=src, fixed=bool(info))

class Scene:
    """정점 색 메쉬 + 텍스쳐 붙은 판을 같이 그림 (광선). parts: [(v, f, 색 또는 None, uv 또는 None, 텍스쳐 번호 -1)]"""
    def __init__(self, parts, textures=()):
        V, F, C, UV, TX = [], [], [], [], []; b = 0
        for v, f, c, uv, tx in parts:
            V.append(v.astype(np.float32)); F.append(f + b); b += len(v)
            C.append(c if c is not None else np.full((len(v), 3), .7, np.float32))
            UV.append(uv if uv is not None else np.zeros((len(v), 2), np.float32)); TX.append(np.full(len(f), tx, np.int32))
        self.V, self.F, self.C, self.UV, self.TX = np.vstack(V), np.vstack(F).astype(np.uint32), np.vstack(C), np.vstack(UV), np.concatenate(TX)
        self.tex = [np.ascontiguousarray(t) for t in textures]      # sRGB uint8 (float 로 바꿔 두면 texrecon 8192² 텍스쳐 여러 장이 메모리를 4 배 먹음 — 읽을 때 바꿈), 위가 v=1 (USD 관례) — 그림 행 0 이 v=1
        self.sc = o3d.t.geometry.RaycastingScene(); self.sc.add_triangles(o3d.core.Tensor(self.V), o3d.core.Tensor(self.F))
    def cast(self, o, d):
        rays = np.concatenate([np.broadcast_to(np.asarray(o, np.float32), d.shape), d], -1).astype(np.float32)
        a = self.sc.cast_rays(o3d.core.Tensor(rays))
        return a["t_hit"].numpy(), a["primitive_ids"].numpy(), a["primitive_uvs"].numpy()
    def shade(self, t, pid, buv, bg=1.0):
        hit = np.isfinite(t); img = np.full(t.shape + (3,), bg, np.float32)
        f = self.F[pid[hit]]; w1, w2 = buv[hit][:, 0:1], buv[hit][:, 1:2]; w0 = 1 - w1 - w2
        col = self.C[f[:, 0]] * w0 + self.C[f[:, 1]] * w1 + self.C[f[:, 2]] * w2
        tx = self.TX[pid[hit]]
        if (tx >= 0).any():
            uv = self.UV[f[:, 0]] * w0 + self.UV[f[:, 1]] * w1 + self.UV[f[:, 2]] * w2
            for k in np.unique(tx[tx >= 0]):
                m = tx == k; T = self.tex[k]; H, W = T.shape[:2]
                x = (uv[m, 0] * W - .5).astype(np.float32); y = ((1 - uv[m, 1]) * H - .5).astype(np.float32)
                x = np.clip(x, 0, W - 1.001); y = np.clip(y, 0, H - 1.001); xi, yi = x.astype(int), y.astype(int); ax, ay = (x - xi)[:, None], (y - yi)[:, None]
                g = lambda a, b: T[a, b].astype(np.float32) / (255 if T.dtype == np.uint8 else 1)
                col[m] = (g(yi, xi) * (1 - ax) + g(yi, xi + 1) * ax) * (1 - ay) + (g(yi + 1, xi) * (1 - ax) + g(yi + 1, xi + 1) * ax) * ay
        img[hit] = col
        return img, hit
    def view(self, T, K, size=None):
        """카메라 광학 → 씬 자세 T, K=(w,h,fx,fy,cx,cy), size=(W,H) 로 크기 바꿈 → (그림 uint8, 맞음, 거리 z)"""
        w, h, fx, fy, cx, cy = K
        W, H = size or (w, h); s = W / w
        u, v = np.meshgrid((np.arange(W) + .5) / s - .5, (np.arange(H) + .5) / s - .5)
        dc = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], -1)
        nrm = np.linalg.norm(dc, axis=-1, keepdims=True)
        d = (dc / nrm) @ T[:3, :3].T
        t, pid, buv = self.cast(T[:3, 3], d.astype(np.float32))
        img, hit = self.shade(t, pid, buv)
        return (np.clip(img, 0, 1) * 255).astype(np.uint8), hit, t / nrm[..., 0]

def base_parts(G, names=("Visual", "FloorFill", "FloorPatch")):
    return [(G[n][0], G[n][1], G[n][2], None, -1) for n in names if n in G]

def read_depth(p):
    return cv2.imread(p, cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0


_TS = {}
def frame_times(video):
    """영상의 프레임마다 시각(ms) — 한 번 훑어 재고 임시 폴더에 적어 둠 (같은 영상이면 다시 재지 않음)"""
    import tempfile, hashlib
    if video in _TS: return _TS[video]
    f = os.path.join(tempfile.gettempdir(), "s2s_frame_times_" + hashlib.md5(f"{os.path.abspath(video)}|{os.path.getsize(video)}".encode()).hexdigest() + ".npy")
    if os.path.exists(f): ts = np.load(f)
    else:
        cap = cv2.VideoCapture(video); ts = []
        while cap.grab(): ts.append(cap.get(cv2.CAP_PROP_POS_MSEC))
        cap.release(); ts = np.array(ts); np.save(f, ts)
    _TS[video] = ts; return ts

def read_frames_exact(video, rows):
    """영상에서 줄 번호의 프레임 (1920×1440 RGB) → {줄: 그림}. 프레임 번호가 아니라 **프레임의 시각**으로 자리를 찾음.
    (번호로 건너뛰면 프레임 간격이 고르지 않은 영상에서 엉뚱한 시각의 프레임이 나오고 — 강의실 촬영, 고른 영상에서도 한 프레임씩 흔들린다. 시각으로 건너뛴 뒤, 읽은 프레임의 시각을 시각표와 견줘 몇 번째인지 확인하며 읽음)"""
    # 빠르게(2026-12-08): 하드웨어 디코딩(D3D11 — 안 되면 CPU 로 저절로) · 건너뛰기(seek)는 목표가 SEEK 프레임 넘게 떨어질 때만.
    # HEVC 는 건너뛸 때마다 앞의 기준 프레임부터 다시 풀어서, 키프레임 간격(약 21 ~ 64 프레임)마다 건너뛰면 차례로 넘기는 것보다 느렸다.
    ts = frame_times(video); n = len(ts); rows = sorted(set(int(r) for r in rows if 0 <= int(r) < n)); out = {}; i = -1
    cap = cv2.VideoCapture(video, cv2.CAP_FFMPEG, [cv2.CAP_PROP_HW_ACCELERATION, cv2.VIDEO_ACCELERATION_ANY]) if os.environ.get("S2S_HWDEC", "1") == "1" else cv2.VideoCapture(video)
    if not cap.isOpened(): cap = cv2.VideoCapture(video)
    SEEK = int(os.environ.get("S2S_SEEK", "400"))          # i = 방금 잡은 프레임의 번호
    for r in rows:
        if r <= i: continue
        if i < 0 or r - i > SEEK:
            cap.set(cv2.CAP_PROP_POS_MSEC, float(ts[max(r - 20, 0)])); i = None
        while True:
            if not cap.grab(): break
            t = cap.get(cv2.CAP_PROP_POS_MSEC)
            if i is None:
                lo = max(r - 400, 0); i = lo + int(np.argmin(np.abs(ts[lo:r + 400] - t)))
            else: i += 1
            if i >= r: break
        if i == r:
            ok, f = cap.retrieve()
            if ok: out[r] = f[:, :, ::-1].copy()
        elif i is None or i > r:                                    # 건너뛴 자리가 목표를 지나침 → 처음부터 차례대로
            cap.release(); cap = cv2.VideoCapture(video); i = -1
            while i < r and cap.grab(): i += 1
            if i == r:
                ok, f = cap.retrieve()
                if ok: out[r] = f[:, :, ::-1].copy()
    cap.release(); return out
