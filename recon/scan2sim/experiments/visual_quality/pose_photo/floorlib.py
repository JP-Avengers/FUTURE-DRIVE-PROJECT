"""Floor-photo measurement helpers (copied from the scratch harness measure_floor_sh0/lib.py; only the paths changed).
Reads <WORK>/state.pkl + <WORK>/frames/ written by prep.py.  WORK = env POSE_PHOTO_WORK (scratch folder, not in the repo)."""
import sys, os, pickle, math
import numpy as np, cv2
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import vt
from scipy import ndimage as ndi, fft as sfft
HERE = os.environ.get("POSE_PHOTO_WORK", "")
CELL, TPC = vt.CELL, vt.TPC
CM = CELL / TPC * 100          # cm per texel (0.5)
PEOPLE = (0, 1450, 1776, 1920)
def people(k, r=70): return any(abs(k - c) <= r for c in PEOPLE)

def load(path=None):
    st = pickle.load(open(path or os.path.join(HERE, "state.pkl"), "rb"))
    st["p"] = {k: (np.array(v) if isinstance(v, list) else v) for k, v in st["p"].items()}
    st["planes"] = [{k: (np.array(v) if isinstance(v, list) else v) for k, v in q.items()} for q in st["planes"]]
    st["sel"] = list(st["ch"]["views"]); st["all"] = st["sel"] + sorted(st["extra"])
    st["validc"] = {**{k: st["ch"]["valid"][k] for k in st["sel"]}, **st["extra"]}
    return st

def photo(k): return cv2.imread(os.path.join(HERE, "frames", f"{k:05d}.png"))[:, :, ::-1]

def rect(st, k, ph=None, pad=20, Ta=None, region=None):
    """photo k -> floor texture space (5 mm texel, row 0 = top = +e2) over the padded bbox of its valid cells.
    -> dict(x0, y0, w, h, rgb uint8, m bool (valid cell & inside the photo))"""
    ch, p = st["ch"], st["p"]; ny, nx = ch["sup"].shape
    vf = st["validc"][k][::-1]
    if region is None:
        jj, ii = np.nonzero(vf)
        cy0, cy1, cx0, cx1 = max(0, jj.min() - pad), min(ny, jj.max() + 1 + pad), max(0, ii.min() - pad), min(nx, ii.max() + 1 + pad)
    else: cx0, cy0, cx1, cy1 = region
    x0, y0, w, h = cx0 * TPC, cy0 * TPC, (cx1 - cx0) * TPC, (cy1 - cy0) * TPC
    H = vt.homography(p, ch, st["cam"]["T"][k], st["cam"]["Kf"][k])
    if Ta is not None: H = H @ Ta
    if ph is None: ph = photo(k)
    rgb = vt.warp(ph, H, (nx * TPC, ny * TPC), (x0, y0, w, h))
    Hc = H @ np.array([[1, 0, x0], [0, 1, y0], [0, 0, 1.0]])
    ins = cv2.warpPerspective(np.full(ph.shape[:2], 255, np.uint8), Hc, (w, h), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP) > 0
    m = cv2.resize(vf[cy0:cy1, cx0:cx1].astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
    return dict(k=k, x0=x0, y0=y0, w=w, h=h, rgb=rgb, m=m & ins, ins=ins)

def loggray(rgb): return np.log(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(np.float32) / 255 + 0.03)

def bandpass(g, m, s1, s2):
    a, _ = vt.nblur(g, m, s1); b, _ = vt.nblur(g, m, s2); return (a - b).astype(np.float32)

def prep_rect(r, erode=4):
    g = loggray(r["rgb"]); r["bp"] = bandpass(g, r["m"], 1.2, 6.0)
    r["me"] = cv2.erode(r["m"].astype(np.uint8), np.ones((3, 3), np.uint8), iterations=erode) > 0
    c = bandpass(g, r["m"], 2.0, 10.0)
    hh, ww = r["h"] // 2, r["w"] // 2
    r["bpc"] = cv2.resize(c, (ww, hh), interpolation=cv2.INTER_AREA)
    r["mc"] = cv2.resize(r["me"].astype(np.float32), (ww, hh), interpolation=cv2.INTER_AREA) > 0.99
    return r

def crop2(ra, rb, key, mkey, s=1):
    """common bbox of two rectified crops (scale s: 1 fine, 2 coarse) -> a, ma, b, mb, (X0, Y0) in that scale's texels"""
    X0, Y0 = max(ra["x0"], rb["x0"]) // s, max(ra["y0"], rb["y0"]) // s
    X1, Y1 = min(ra["x0"] + ra["w"], rb["x0"] + rb["w"]) // s, min(ra["y0"] + ra["h"], rb["y0"] + rb["h"]) // s
    if X1 - X0 < 16 or Y1 - Y0 < 16: return None
    def c(r, k_): return r[k_][Y0 - r["y0"] // s:Y1 - r["y0"] // s, X0 - r["x0"] // s:X1 - r["x0"] // s]
    return c(ra, key), c(ra, mkey), c(rb, key), c(rb, mkey), (X0, Y0)

def coarse_ncc(a, ma, b, mb, R=12):
    """masked NCC over integer shifts s (|s|<=R) with b(x+s) ~ a(x). -> (sx, sy), peak, second peak, at_edge, map"""
    h, w = a.shape; shp = (sfft.next_fast_len(h + R + 1, real=True), sfft.next_fast_len(w + R + 1, real=True))
    ma_, mb_ = ma.astype(np.float32), mb.astype(np.float32); a_, b_ = a * ma_, b * mb_
    F = lambda x: sfft.rfft2(x, shp)
    Fa, Fb, Fa2, Fb2, Fma, Fmb = F(a_), F(b_), F(a_ * a_), F(b_ * b_), F(ma_), F(mb_)
    def cor(X, Y):
        c = sfft.irfft2(np.conj(X) * Y, shp)
        return np.block([[c[-R:, -R:], c[-R:, :R + 1]], [c[:R + 1, -R:], c[:R + 1, :R + 1]]])     # rows sy=-R..R, cols sx=-R..R
    num, da, db, cnt = cor(Fa, Fb), cor(Fa2, Fmb), cor(Fma, Fb2), cor(Fma, Fmb)
    ncc = num / np.sqrt(np.maximum(da * db, 1e-12)); ncc[cnt < 0.5 * cnt[R, R]] = -1
    j, i = np.unravel_index(np.argmax(ncc), ncc.shape); pk = float(ncc[j, i])
    o = ncc.copy(); o[max(0, j - 3):j + 4, max(0, i - 3):i + 4] = -1
    return (i - R, j - R), pk, float(o.max()), bool(abs(i - R) == R or abs(j - R) == R), ncc

def gn(a, ma, b, mb, d0, sub=None, P=0, iters=15, maxdev=6.0, minN=600):
    """Gauss-Newton (ESM) for d with b(x+d) ~ a(x); a is h x w, b is (h+2P) x (w+2P) (same origin minus P).
    -> dict(ok, d, JtJ (2x2, unit-variance images), s2 (residual variance), N, ncc) """
    h, w = a.shape; d = np.array(d0, np.float64); mbf = mb.astype(np.float32)
    m0 = ma if sub is None else (ma & sub)
    ay, ax = np.gradient(a); out = dict(ok=False, d=d.copy(), JtJ=np.zeros((2, 2)), Cx=np.zeros((2, 2)), s2=np.nan, N=0, ncc=np.nan, it=0)
    for it in range(iters):
        M = np.array([[1, 0, d[0] + P], [0, 1, d[1] + P]], np.float32)
        bs = cv2.warpAffine(b, M, (w, h), flags=cv2.INTER_CUBIC | cv2.WARP_INVERSE_MAP, borderValue=0)
        ms = cv2.warpAffine(mbf, M, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderValue=0) > 0.999
        m = m0 & ms; N = int(m.sum())
        if N < minN: return out
        by, bx = np.gradient(bs)
        av, bv = a[m], bs[m]; am, bm = av.mean(), bv.mean(); sa, sb = av.std() + 1e-9, bv.std() + 1e-9
        r = (av - am) / sa - (bv - bm) / sb
        jx, jy = (ax[m] / sa + bx[m] / sb) / 2, (ay[m] / sa + by[m] / sb) / 2
        JtJ = np.array([[(jx * jx).sum(), (jx * jy).sum()], [(jx * jy).sum(), (jy * jy).sum()]], np.float64)
        g = np.array([(jx * r).sum(), (jy * r).sum()], np.float64)
        gax, gay, gbx, gby = ax[m] / sa, ay[m] / sa, bx[m] / sb, by[m] / sb          # cross tensor = curvature of the correlation peak (noise of the two photos is independent, so it does not add to it)
        Cx = np.array([[(gax * gbx).sum(), ((gax * gby).sum() + (gay * gbx).sum()) / 2], [0, (gay * gby).sum()]], np.float64); Cx[1, 0] = Cx[0, 1]
        ev = np.linalg.eigvalsh(JtJ)
        if ev[1] <= 0: return out
        delta = np.linalg.solve(JtJ + np.eye(2) * 1e-4 * ev[1], g)
        n_ = np.linalg.norm(delta)
        if n_ > 2.0: delta *= 2.0 / n_
        out.update(d=d.copy(), JtJ=JtJ, Cx=Cx, s2=float((r * r).mean()), N=N, ncc=float(1 - (r * r).mean() / 2), it=it)
        if n_ < 0.02 or (it >= 12 and n_ < 0.06): out["ok"] = bool(np.linalg.norm(d - np.array(d0)) <= maxdev); return out
        d = d + delta
        if np.linalg.norm(d - np.array(d0)) > maxdev + 2: return out
    return out

def cov(JtJ, s2, c=1.0):
    """formal covariance (texel^2) with correlation inflation c; huge where the direction carries no gradient"""
    w, V = np.linalg.eigh(JtJ); w = np.maximum(w, 1e-9); return (V * (s2 * c / w)) @ V.T

def sds(JtJ, s2, c=1.0):
    """-> (sd along weak axis, sd along strong axis, weak-axis unit vector) in texels"""
    w, V = np.linalg.eigh(JtJ); w = np.maximum(w, 1e-9); sd = np.sqrt(s2 * c / w); return float(sd[0]), float(sd[1]), V[:, 0]
