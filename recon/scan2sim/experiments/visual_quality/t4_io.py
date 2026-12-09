"""texrecon 결과 읽기 → 판 형식 → GLB 를 빠르게 (결과는 그대로).
- read_obj_fast(path): texrecon_run.read_obj 와 같은 dict(비트까지 같음). 파일을 통째로 읽어 줄 종류를 numpy 로 가르고, 숫자는 바이트에서 바로 셈(조각을 스레드로 동시에).
  texrecon 이 쓰는 꼴(v x y z · vt u v · f a/b/c ×3, 숫자는 '-0.123456' 꼴)만 빠른 길 — 탭 · 지수 · 사각형 · 면 없는 재질 등이 보이면 원래 read_obj 로 넘김.
- convert_atlases(pairs, quality=94): PNG → JPEG 를 스레드로 동시에 (cv2 는 읽기 · 쓰기 동안 GIL 을 놓음). 원래와 같은 바이트.
- export_glb_fast(job, out, dst, tex=4096): export_glb.py 와 같은 GLB(바이트까지 같음).
  · 그림 풀기 · 줄이기 · JPEG 다시 담기를 스레드로 미리 (export_glb.py 는 하나씩, 담기는 trimesh 가 내보낼 때)
  · trimesh 가 재질이 같은지 보려고 그림마다 화소 전체를 bytes 로 바꿔 hash 하던 것(147 장에 7.6 초) → 스레드에서 구한 화소 sha256 으로 같은 규칙
  · 시작 시점(vtc.cameras)은 자식 프로세스에서 동시에
  python t4_io.py export <작업> <vt 출력> <결과.glb> [--tex=4096] [--workers=8] [--no-cam-proc] [--raw-jpeg]
  --raw-jpeg: 줄일 필요 없는 RGB JPEG 는 원래 파일 바이트를 그대로 담음 — 결과가 달라짐: 지금 GLB 의 그림은 trimesh 가 PIL 기본 품질 75 로 다시 담은 것(q94 → q75),
  이것은 원래 q94 그대로라 화질은 낫지만 파일이 큼(이 방: 80 → 131 MB)."""
import sys, os, glob, json, io, hashlib
from concurrent.futures import ThreadPoolExecutor
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------- OBJ

def _slow_read_obj(path):
    if HERE not in sys.path: sys.path.insert(0, HERE)
    from texrecon_run import read_obj
    return read_obj(path)

def _section(data, st, en, idx):
    """줄 번호들(idx, 오름차순)의 줄을 이어 붙인 bytes — 이어진 줄은 한 번에 자름"""
    if not len(idx): return b""
    br = np.flatnonzero(np.diff(idx) != 1); a = np.r_[idx[0], idx[br + 1]]; b = np.r_[idx[br], idx[-1]]
    return b"\n".join(data[st[i]:en[j]] for i, j in zip(a.tolist(), b.tolist()))

_P10 = np.array([float(10 ** i) for i in range(23)])                                     # 10^i 정확히 (pow 를 믿지 않음)

def _pieces(sec, n):
    """줄 경계에서 ≈n 조각으로 (조각 끝의 줄 바꿈은 뺌)"""
    out, a, L = [], 0, len(sec)
    for i in range(1, n):
        j = sec.find(b"\n", max(a, L * i // n))
        if j < 0: break
        out.append(sec[a:j]); a = j + 1
    out.append(sec[a:])
    return out

_HEAD = {"v": (b"v", 3), "vt": (b"vt", 2), "f": (b"f", None)}

def _parse_piece(piece, kind):
    """줄들(같은 종류) → (숫자들, 줄마다 낱말 수 T) 또는 None.
    낱말 = '-' '.' 숫자 가 이어진 것. 그 밖에 있어도 되는 글자는 빈칸 · 줄 바꿈 · 줄 머리 글자(v / vt / f) · (면만) '/' 뿐 — 하나라도 다른 글자면 None.
    줄마다 낱말이 꼭 T 개이고, 면은 낱말 앞 글자가 꼭짓점마다 ' ' '/' '/' 이어야 함 → 원래의 split() 과 같은 낱말."""
    head, T = _HEAD[kind]; s = np.frombuffer(piece, np.uint8); n = len(s)
    nl = np.flatnonzero(s == 10); nlines = len(nl) + 1
    tok = (s >= 45) & (s <= 57); nsl = int(np.count_nonzero(s == 47))
    if nsl:
        if kind != "f": return None
        tok &= s != 47
    nhead = sum(int(np.count_nonzero(s == c)) for c in head)
    if nhead != nlines * len(head) or int(np.count_nonzero(tok)) + nsl + nhead + len(nl) + int(np.count_nonzero(s == 32)) != n: return None
    st = np.flatnonzero(tok[1:] > tok[:-1]) + 1; en = np.flatnonzero(tok[:-1] > tok[1:]) + 1  # 줄 머리 글자가 있어 0 번 글자는 낱말이 아님
    if n and tok[-1]: en = np.r_[en, n]
    if T is None: T = int(np.searchsorted(st, nl[0])) if len(nl) else len(st)
    if T < 1 or len(st) != T * nlines or len(en) != len(st): return None
    if len(nl) and (np.any(en[T - 1:-1:T] > nl) or np.any(st[T::T] < nl)): return None    # 줄 i 의 낱말 = T·i … T·i+T−1
    sb = s[st - 1]
    if kind != "f":
        if np.any(sb != 32): return None
        return _floats(s, st, en), T
    if T not in (6, 9): return None
    sb = sb.reshape(-1, T // 3)                                                             # 낱말 앞 글자: 꼭짓점 첫 낱말은 빈칸, 나머지는 '/'
    if np.any(sb[:, 0] != 32) or np.any(sb[:, 1:] != 47): return None
    return _ints(s, st, en), T

def _digits(s, a, b, dtype):
    """s[a:b] 가 모두 숫자인 낱말들 → 정수. 오른쪽 글자부터 자리값을 곱해 더함(가리기 없는 벡터 연산)"""
    ln = b - a; v = np.zeros(len(a), dtype); idx = b - 1; p = 1
    for j in range(int(ln.max()) if len(ln) else 0):
        d = s.take(idx, mode="clip").astype(dtype); d -= 48; d *= (ln > j); d *= p; v += d; idx -= 1; p *= 10   # j ≥ 길이면 곱해서 0
    return v

def _ints(s, st, en):
    """숫자만으로 된 낱말 → int64 (아니면 None)"""
    ln = en - st
    if not len(ln) or ln.min() < 1 or ln.max() > 18 or int(np.count_nonzero((s >= 48) & (s <= 57))) != int(ln.sum()): return None
    return _digits(s, st, en, np.int32 if ln.max() <= 9 else np.int64).astype(np.int64, copy=False)

def _floats(s, st, en):
    """'[-]숫자.숫자' 꼴(지수 없음, 숫자 15 자리 이하) 낱말 → float64. 정수 m(< 2^53) ÷ 10^k(정확) 는 IEEE 나눗셈 한 번이라 바르게 반올림됨 = float(낱말) 과 비트까지 같음"""
    ln = en - st; N = len(st)
    if not N: return np.zeros(0)
    neg = s[st] == 45; dp = np.flatnonzero(s == 46)
    if len(dp) != N or np.any(dp < st) or np.any(dp >= en): return None                   # 낱말마다 점 하나
    nd = ln - 1 - neg; k = en - dp - 1
    if nd.min() < 1 or nd.max() > 15 or int(np.count_nonzero((s >= 48) & (s <= 57))) != int(nd.sum()) or int(np.count_nonzero(s == 45)) != int(neg.sum()): return None
    m = _digits(s, st + neg, dp, np.int64); m *= _P10i[k]; m += _digits(s, dp + 1, en, np.int64)   # 정수부 · 10^k + 소수부
    x = m.astype(np.float64); x /= _P10[k]; np.negative(x, out=x, where=neg)
    return x

_P10i = np.array([10 ** i for i in range(19)], np.int64)

def _fast_parse(path):
    """→ (V, VT, 재질 이름 순서, 면 (F,3,K) int64, 면마다 재질 번호) 또는 None(형식이 달라 원래 방식으로).
    줄마다 낱말 수가 꼭 맞을 때만(v 3 · vt 2 · f 꼭짓점 3 개 × v/vt[/vn]) — 그래야 원래의 split()[1:4] · [1:3] · 앞의 3 꼭짓점과 같음. 숫자 아닌 글자(탭 · 지수 · nan …)가 있으면 None."""
    with open(path, "rb") as fp: data = fp.read()
    if b"\r" in data: data = data.replace(b"\r\n", b"\n").replace(b"\r", b"\n")       # 글 모드의 줄 바꿈과 같게
    buf = np.frombuffer(data, np.uint8); n = len(buf)
    if n == 0: return None
    nl = np.flatnonzero(buf == 10); st = np.r_[0, nl + 1]; en = np.r_[nl, n]; ok = st < n; st, en = st[ok], en[ok]
    c0, c1, c2 = (buf[np.minimum(st + k, n - 1)] for k in range(3))                        # 짧은 줄이면 줄 바꿈이나 다음 줄 글자 — 앞 글자에서 이미 걸러짐
    iv = np.flatnonzero((c0 == 118) & (c1 == 32)); ivt = np.flatnonzero((c0 == 118) & (c1 == 116) & (c2 == 32)); i_f = np.flatnonzero((c0 == 102) & (c1 == 32))
    iu = np.array([i for i in np.flatnonzero(c0 == 117).tolist() if data[st[i]:st[i] + 7] == b"usemtl "], np.int64)
    if not len(iv) or not len(i_f) or not len(iu): return None
    nw = os.cpu_count() or 4; secs = {"v": _section(data, st, en, iv), "vt": _section(data, st, en, ivt), "f": _section(data, st, en, i_f)}
    tasks = [(kd, pc) for kd in ("v", "vt", "f") if secs[kd] for pc in _pieces(secs[kd], nw)]
    with ThreadPoolExecutor(nw) as ex: res = list(ex.map(lambda t: _parse_piece(t[1], t[0]), tasks))   # numpy 는 계산 동안 GIL 을 놓음 → 조각을 동시에
    if any(r is None or r[0] is None for r in res): return None
    got = {kd: [r for (k_, _), r in zip(tasks, res) if k_ == kd] for kd in ("v", "vt", "f")}
    Ts = {r[1] for r in got["f"]}
    if len(Ts) != 1: return None
    K = Ts.pop() // 3; V = np.concatenate([r[0] for r in got["v"]]); VT = np.concatenate([r[0] for r in got["vt"]]) if got["vt"] else np.zeros(0); I = np.concatenate([r[0] for r in got["f"]])
    if len(V) != 3 * len(iv) or len(VT) != 2 * len(ivt) or len(I) != 3 * K * len(i_f): return None
    k = np.searchsorted(iu, i_f) - 1
    if k.min() < 0: return None                                                            # usemtl 앞의 면 → 원래 방식(오류)
    names = [data[st[i]:en[i]].decode("utf-8", errors="ignore").split()[1] for i in iu.tolist()]
    order = {}
    for nm in names: order.setdefault(nm, len(order))
    um = np.array([order[nm] for nm in names], np.int64); fm = um[k]
    if len(np.unique(fm)) != len(order): return None                                       # 면 없는 재질 → 원래 방식(원래도 거기서 멈춤)
    return V.reshape(-1, 3), VT.reshape(-1, 2), list(order), I.reshape(-1, 3, K), fm

def read_obj_fast(path):
    """texrecon OBJ → 재질마다 (꼭짓점 위치 (F,3,3) float64, uv (F,3,2) float64, 텍스쳐 파일) — texrecon_run.read_obj 와 같음"""
    r = _fast_parse(path)
    if r is None: return _slow_read_obj(path)
    V, VT, names, I, fm = r; d = os.path.dirname(path); name = None; mtl = {}
    for ln in open(os.path.join(d, os.path.basename(path)[:-4] + ".mtl"), encoding="utf-8", errors="ignore"):
        if ln.startswith("newmtl "): name = ln.split()[1]
        elif ln.strip().startswith("map_Kd ") and name: mtl[name] = os.path.join(d, ln.split(None, 1)[1].strip())
    o = np.argsort(fm, kind="stable"); cut = np.searchsorted(fm[o], np.arange(1, len(names))); res = {}
    for m, sel in zip(names, np.split(o, cut)):
        a = I[sel][:, :, :2] - 1; res[m] = (V[a[:, :, 0]], VT[a[:, :, 1]], mtl.get(m))
    return res

# ---------------------------------------------------------------- PNG → JPEG

def _convert_one(src, dst, quality):
    import cv2
    im = cv2.imread(src); cv2.imwrite(dst, im, [cv2.IMWRITE_JPEG_QUALITY, quality])       # texrecon_run.cmd_load 와 같은 두 줄
    return dst

def convert_atlases(pairs, quality=94, workers=None):
    """[(png, jpg), ...] 를 동시에 바꿈. 큰 파일부터 맡겨 마지막에 큰 것 하나만 남는 일을 줄임. 돌려줌: jpg 경로들(넣은 순서)"""
    pairs = list(pairs)
    if not pairs: return []
    order = sorted(range(len(pairs)), key=lambda i: -os.path.getsize(pairs[i][0]))
    with ThreadPoolExecutor(workers or os.cpu_count()) as ex:
        futs = {i: ex.submit(_convert_one, pairs[i][0], pairs[i][1], quality) for i in order}
        return [futs[i].result() for i in range(len(pairs))]

# ---------------------------------------------------------------- GLB

def _prep_sheet(p, tex, raw_jpeg):
    """판 하나: npz 읽기 + 그림 풀기 · 줄이기 · JPEG 로 담기를 미리(스레드). export_glb.py 가 하던 것과 같은 PIL 호출 → 같은 바이트"""
    from PIL import Image
    s = np.load(p); f = s["f"]
    if len(f) == 0: return None
    v, uv, jp = s["v"], s["uv"], p[:-4] + ".jpg"
    if raw_jpeg:
        im = Image.open(jp)
        if im.format == "JPEG" and im.mode == "RGB" and max(im.size) <= tex:
            with open(jp, "rb") as fp: data = fp.read()
            return v, f, uv, _attach(im, data), hashlib.sha256(data).digest()
        im.close()
    im = Image.open(jp); im.decodermaxblock = max(im.decodermaxblock, os.path.getsize(jp) + 1)   # 파일을 한 번에 풀게(64 KB 씩이면 조각마다 GIL 을 다시 잡아 스레드가 서로 막음) — 화소는 같음
    im = im.convert("RGB")
    if max(im.size) > tex: k = tex / max(im.size); im = im.resize((max(1, int(im.size[0] * k)), max(1, int(im.size[1] * k))), Image.LANCZOS)
    im.format = "JPEG"
    key = hashlib.sha256(_pixel_bytes(im)).digest()                                       # trimesh 의 재질 hash 가 견주던 화소 bytes(= im.tobytes()) 의 요약
    bio = io.BytesIO(); im.save(bio, format="JPEG")                                       # trimesh._append_image 가 할 img.save(f, format="JPEG") 그대로
    return v, f, uv, _attach(im, bio.getvalue()), key

def _pixel_bytes(im):
    """im.tobytes() 와 같은 bytes 를 raw 인코더 한 번 부르기로 (tobytes 는 64 KB 씩 수천 번 — 그때마다 GIL). 안 되면 tobytes"""
    from PIL import Image
    try:
        im.load(); e = Image._getencoder(im.mode, "raw", im.mode)
        try:
            e.setimage(im.im, (0, 0, *im.size)); out = []
            while True:
                _, err, data = e.encode(max(65536, im.width * 4, im.width * im.height * 4 + 64)); out.append(data)
                if err: break
        finally: e.cleanup()
        if err < 0: raise RuntimeError(err)
        return b"".join(out)
    except Exception:
        return im.tobytes()

def _attach(im, data):
    """trimesh 가 부를 im.save(f, format="JPEG") 가 미리 만든 바이트를 쓰게 함(다른 형식이면 원래 save)"""
    from PIL import Image
    def save(fp, format=None, **kw):
        if str(format).upper() in ("JPEG", "JPG") and not kw: fp.write(data); return
        return Image.Image.save(im, fp, format=format, **kw)
    im.save = save
    return im

_KEYED = None
def _keyed_material():
    """hash 만 바꾼 PBRMaterial: 그림 자리에 화소 요약을 넣어 같은 규칙(모든 값의 bytes 를 이어 붙여 hash)으로 견줌"""
    global _KEYED
    if _KEYED is None:
        from trimesh.visual.material import PBRMaterial
        class KeyedPBR(PBRMaterial):
            _img_key = None
            def __hash__(self):
                if self._img_key is None: return PBRMaterial.__hash__(self)
                return hash(b"".join(self._img_key if k == "baseColorTexture" else np.asanyarray(v).tobytes() for k, v in self._data.items() if v is not None))
        _KEYED = KeyedPBR
    return _KEYED

_T0 = [None]
def _tick(what):
    import time
    if os.environ.get("T4_TIMING"):
        t = time.perf_counter(); _T0[0] = _T0[0] or t; print(f"[t4_io {t - _T0[0]:6.2f}s] {what}", file=sys.stderr, flush=True)

_R = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)                                 # (x, y, z) → (x, z, −y): Z 위 → Y 위

def start_view(job):
    """export_glb.py 의 시작 시점 문자열(촬영자가 다닌 자리들의 가운데에서, 거기를 지날 때 보던 쪽으로) — 같은 계산"""
    if HERE not in sys.path: sys.path.insert(0, HERE)
    import vtc
    cam = vtc.cameras(job); Cc = cam["T"][:, :3, 3]; mid = np.median(Cc, 0); k = int(np.argmin(np.linalg.norm(Cc[:, :2] - mid[:2], axis=1)))
    fw = cam["T"][k][:3, 2] * [1, 1, 0]; fw /= np.linalg.norm(fw) + 1e-9; eye = np.r_[mid[:2], Cc[k, 2]] @ _R.T; look = (np.r_[mid[:2], Cc[k, 2] - 0.3] + 2.0 * fw) @ _R.T
    return ",".join(f"{x:.2f}" for x in np.r_[eye, look])

def export_glb_fast(job, out, dst, tex=4096, raw_jpeg=False, workers=None, cam_proc=True):
    """export_glb.py <job> <out> <dst> --tex=<tex> 와 같은 GLB. 돌려줌: export_glb.py 가 찍는 dict.
    cam_proc: 시작 시점(vtc.cameras — 키프레임마다 파일 확인 · yaml 읽기로 파이썬만 2.5 초+)을 다른 프로세스에서 동시에. 같은 프로세스의 스레드로 돌리면 GIL 을 다퉈 trimesh 불러오기까지 느려졌다."""
    import subprocess
    _tick("start")
    camp = subprocess.Popen([sys.executable, os.path.abspath(__file__), "start", job], stdout=subprocess.PIPE) if cam_proc else None
    try: return _export(job, out, dst, tex, raw_jpeg, workers, camp)
    finally:
        if camp is not None and camp.poll() is None: camp.kill()                          # 도중에 멈추면 자식도 끝냄

def _export(job, out, dst, tex, raw_jpeg, workers, camp):
    sheets = sorted(glob.glob(os.path.join(out, "sheet_*.npz")))
    if HERE not in sys.path: sys.path.insert(0, HERE)
    import trimesh, vtc; _tick("imports")                                                   # 그림 스레드보다 먼저: 같이 돌리면 불러오기가 3 배 느려졌다
    ex = ThreadPoolExecutor(workers or os.cpu_count()); jobs = [ex.submit(_prep_sheet, p, tex, raw_jpeg) for p in sheets]
    G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; drop = np.load(os.path.join(out, "visual_drop.npy")); sc = trimesh.Scene(); _tick("read_prims")
    if os.path.exists(os.path.join(out, "visual_points.npy")): V = np.load(os.path.join(out, "visual_points.npy"))
    R = _R
    def colored(v, f, c, name):
        if len(f) == 0: return
        used = np.unique(f); remap = np.full(len(v), -1); remap[used] = np.arange(len(used)); lin = vtc.srgb2lin(np.clip(c[used], 0, 1))
        m = trimesh.Trimesh(v[used] @ R.T, remap[f], vertex_colors=np.c_[(lin * 255).astype(np.uint8), np.full(len(used), 255, np.uint8)], process=False); sc.add_geometry(m, geom_name=name)
    if os.path.exists(os.path.join(out, "visual_colors.npy")): C = np.load(os.path.join(out, "visual_colors.npy"))
    colored(V, F[~drop], C, "Visual")
    for n in ("FloorFill", "FloorPatch"):
        if n in G and G[n][2] is not None: colored(G[n][0], G[n][1], G[n][2], n)
    bp = os.path.join(out, "backdrop.npz")
    if os.path.exists(bp): b = np.load(bp); colored(b["v"], b["f"], b["c"], "Backdrop")
    _tick("colored"); KP = _keyed_material()
    for p, j in zip(sheets, jobs):
        r = j.result()
        if r is None: continue
        v, f, uv, im, key = r
        mat = KP(baseColorTexture=im, doubleSided=True, metallicFactor=0.0, roughnessFactor=1.0); mat._img_key = key
        m = trimesh.Trimesh(v.astype(np.float64) @ R.T, f, visual=trimesh.visual.TextureVisuals(uv=uv.astype(np.float64), material=mat), process=False); sc.add_geometry(m, geom_name=os.path.basename(p)[:-4])
    ex.shutdown(); _tick("sheets")
    for p in sorted(glob.glob(os.path.join(out, "extra_*.npz"))): e = np.load(p); colored(e["v"], e["f"], e["c"], os.path.basename(p)[:-4])
    if camp is None: start = start_view(job)
    else:
        so = camp.communicate()[0].decode("utf-8", errors="replace"); line = [l for l in so.splitlines() if l.startswith("T4_START ")]
        if camp.returncode != 0 or not line: raise RuntimeError(f"시작 시점 계산(vtc.cameras) 실패 — 코드 {camp.returncode}\n{so[-2000:]}")
        start = line[-1][9:].strip()
    _tick("cameras"); sc.export(dst); _tick("export")
    return dict(start=start, glb=dst, mb=round(os.path.getsize(dst) / 1e6, 1), parts=len(sc.geometry), visual_faces=int((~drop).sum()))

if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    if a[:1] == ["export"]:
        TEX = int(next((x[6:] for x in sys.argv if x.startswith("--tex=")), 4096)); W = int(next((x[10:] for x in sys.argv if x.startswith("--workers=")), 0)) or None
        print(json.dumps(export_glb_fast(*a[1:4], tex=TEX, raw_jpeg="--raw-jpeg" in sys.argv, workers=W, cam_proc="--no-cam-proc" not in sys.argv), ensure_ascii=False))
    elif a[:1] == ["start"]: print("T4_START " + start_view(a[1]), flush=True)                # export_glb_fast 가 부르는 자식 프로세스
    else: print(__doc__)
