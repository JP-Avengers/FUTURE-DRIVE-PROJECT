"""pose_photo 공통: 경로 · 바닥 평면 좌표 · 자세 고침 행렬 · 잣대(바닥 사진 어긋남 통계).
경로는 환경 변수로만 받음 (저장소에 개인 경로 없음):
  S2S_LAB_JOB      엔진을 돌린 작업 폴더 (poses_override.npy 가 있는 곳)
  POSE_PHOTO_WORK  바닥 측정 작업 폴더 (prep.py 가 만든 state.pkl + frames/, 결과 pkl · npy 도 여기에)
좌표 약속
  맵 좌표   = poses_override.npy 의 좌표 (카메라 광학 → 맵).  씬 좌표 = T_input_to_scene @ 맵.  state.pkl 의 자세는 씬 좌표.
  평면 좌표 = 바닥 평면 위 (s1, s2) = (X·e1, X·e2) [m], (e1, e2, n) 오른손 좌표계 (vt.plane_axes).
  텍셀     = 바닥 텍스쳐 그림 (x 오른쪽 = +e1, y 아래 = -e2), 한 텍셀 0.5 cm.
  쌍 측정 d (텍셀): 사진 b 의 x+d 자리 = 사진 a 의 x 자리 (floorlib.gn).  사진 k 가 바닥을 err_k(X) 만큼 밀어 놓았다면 d = err_b - err_a.
  자세 오차 모형: 추정 자세 = E_k · 참 자세, E_k = 바닥 법선 축 회전 θ_k (카메라 중심 c_k 둘레) + 평면 안 이동 t_k
    → err_k(X) = t_k + (R(θ_k) - I)(X - c_k).  고친 자세 = E_k^-1 · 추정 자세 (그 카메라가 본 벽 · 가구도 같이 움직임)."""
import os, sys, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
import floorlib as fl, vt

TS = vt.CELL / vt.TPC                 # m per texel (0.005)
J = np.array([[0, -1.0], [1.0, 0]])  # 평면에서 +90도 회전
GATE = (0.3, 0.05, 0.2)               # m2.py 와 같은 문턱 (peak NCC, peak - 2nd peak, fine NCC)


def job(): return os.environ["S2S_LAB_JOB"]
def work(*a): return os.path.join(os.environ["POSE_PHOTO_WORK"], *a)

def T_scene(jb=None):
    return np.array(json.load(open(os.path.join(jb or job(), "build", "transform.json"), encoding="utf-8"))["T_input_to_scene"])

def poses_current(jb=None):
    """지금 자세 (맵 좌표, 키프레임 순서) = <job>/poses_override.npy"""
    return np.load(os.path.join(jb or job(), "poses_override.npy"))

def plane(st):
    p = st["p"]; e1, e2 = vt.plane_axes(p); return np.asarray(e1, float), np.asarray(e2, float), np.asarray(p["n"], float), float(p["d"])

def texel_to_plane(st, x, y):
    """텍셀 자리 (화소 번호, 화소 중심 = 정수) → 평면 좌표 (s1, s2) m"""
    ch = st["ch"]; Hh = ch["ny"] * vt.TPC
    return np.stack([ch["x0"] + TS * (np.asarray(x, float) + .5), ch["y0"] + Hh * TS - TS * (np.asarray(y, float) + .5)], -1)

def dtex_to_plane(d):
    d = np.asarray(d, float); return np.stack([d[..., 0] * TS, -d[..., 1] * TS], -1)

def cam_centres_plane(st, P_scene):
    e1, e2, _, _ = plane(st); c = P_scene[:, :3, 3]; return np.stack([c @ e1, c @ e2], 1)

def E_matrix(st, t, th, c2):
    """오차 변환 E (씬 좌표 4×4): X → X + B2 [ (R(θ) - I)(s(X) - c2) + t ]"""
    e1, e2, n, _ = plane(st); B2 = np.stack([e1, e2], 1)
    R2 = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    E = np.eye(4); E[:3, :3] = np.eye(3) + B2 @ (R2 - np.eye(2)) @ B2.T
    E[:3, 3] = B2 @ (np.asarray(t, float) - (R2 - np.eye(2)) @ np.asarray(c2, float)); return E

def apply_correction(st, P_map, t, th, Tsc=None):
    """키프레임마다 (t_k [m, 평면], θ_k [rad]) 오차를 걷어 낸 자세 → (맵 좌표 N×4×4, 씬 좌표 N×4×4)"""
    Tsc = T_scene() if Tsc is None else Tsc; Ti = np.linalg.inv(Tsc)
    Ps = np.einsum("ij,njk->nik", Tsc, P_map); c2 = cam_centres_plane(st, Ps); out_s = np.empty_like(Ps)
    for k in range(len(Ps)): out_s[k] = np.linalg.inv(E_matrix(st, t[k], th[k], c2[k])) @ Ps[k]
    return np.einsum("ij,njk->nik", Ti, out_s), out_s


# ───────── 잣대: m2.py 와 같은 보정 · 분류 (split-half 로 불확실성 부풀림 c 를 잰 뒤, 문턱 · sd 로 쓸 수 있는 쌍만)
def covx(Cx, s2, c):
    w, V = np.linalg.eigh(Cx); w = np.where(w > 1e-6, w, 1e-6); return (V * (s2 * c / w)) @ V.T, np.sqrt(s2 * c / w), V

def calibrate(P):
    ch2 = []
    for e in P:
        if not e["ok"] or not e["half"][0]: continue
        dd = e["half"][1] - e["half"][2]; C, _, _ = covx(e["Cx"], e["s2"], 1.0); ch2.append(dd @ np.linalg.solve(4 * C, dd))
    return float(np.median(ch2) / (2 * np.log(2)))

def classify(e, c_cal, gate=GATE):
    if not e.get("ok"): return "bad"
    _, sd, _ = covx(e["Cx"], e["s2"], c_cal); SDMAX = 0.25 / fl.CM
    if e["pk"] < gate[0] or e["pk"] - e["pk2"] < gate[1] or e["ncc"] < gate[2]: return "bad"
    if sd.min() > SDMAX: return "bad"
    return "2d" if sd.max() <= SDMAX else "1d"

def good_pairs(m):
    """측정 pkl → {(a, b): e} 쓸 수 있는 쌍만 (m2.py 의 shift_med_cm 과 같은 모음)"""
    c = calibrate(m["pairs"]); return {(e["a"], e["b"]): e for e in m["pairs"] if classify(e, c) != "bad"}, c

def stats_cm(v):
    v = np.asarray(v, float)
    return dict(n=int(len(v)), med_cm=round(float(np.median(v)), 2) if len(v) else None, p90_cm=round(float(np.percentile(v, 90)), 2) if len(v) else None)


# ───────── 잣대: 깊이 일관성. s2c.driftcurve / s2c.build_mesh 가 지금 s2c.py 에 없으면(커밋 1b2a368 에서 빠짐) 그 전 판(eefcb59)을 글자 그대로 씀
def _driftcurve_copy(d, P, step=8, max_pairs=500, seed=0):
    import s2c
    fr = d["fr"]; w, h, fx, fy, cx, cy = d["K"]; ks = np.arange(0, len(fr["ids"]), step); t = d["t"][ks]
    u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8)); u, v = u.ravel(), v.ravel(); D = [s2c.depth(d, k) for k in ks]
    def pair(a, b):
        z = D[a][v, u]; m = (z > 0.3) & (z < 3.5); z = z[m]
        if len(z) < 100: return None
        X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ P[ks[a]][:3, :3].T + P[ks[a]][:3, 3]
        Xc = (X - P[ks[b]][:3, 3]) @ P[ks[b]][:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
        uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
        inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
        if inb.sum() < 120: return None
        dd = D[b][vv[inb], uu[inb]]; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); near = e < 0.4
        if near.sum() < 80 or near.mean() < 0.5: return None
        return float(np.median(e[near]))
    rng = np.random.default_rng(seed); out = []
    for lo, hi in s2c.BINS:
        I, Jx = np.nonzero((t[None, :] - t[:, None] > lo) & (t[None, :] - t[:, None] <= hi))
        if not len(I): continue
        sel = rng.permutation(len(I))[:3000]; r = []
        for a, b in zip(I[sel], Jx[sel]):
            e = pair(a, b)
            if e is not None: r.append(e)
            if len(r) >= max_pairs: break
        out.append(dict(gap_s=f"{lo}-{hi}", pairs=len(r), med_cm=round(100 * float(np.median(r)), 2) if len(r) >= 20 else None, p90_cm=round(100 * float(np.percentile(r, 90)), 2) if len(r) >= 20 else None))
    return out

def _build_mesh_copy(d, P, out_dir, voxel=0.02, depth_map_root=None):
    from scan2sim import stray_mesh
    t = d["t"]; fixed = {round(float(a), 6): T for a, T in zip(t, P)}
    pf = lambda times, poses: (np.array([fixed[round(float(a), 6)] for a in times]), dict(method="given", applied=True, status="applied", steps=[]))
    stray_mesh.build(depth_map_root or d["mp"], out_dir, voxel=voxel, log=lambda s: None, pose_fix=pf, capture=None)
    return os.path.join(out_dir, "mesh_raw.ply")

def driftcurve(d, P, **kw):
    import s2c; return getattr(s2c, "driftcurve", _driftcurve_copy)(d, P, **kw)

def build_mesh(d, P, out_dir, **kw):
    import s2c; return getattr(s2c, "build_mesh", _build_mesh_copy)(d, P, out_dir, **kw)
