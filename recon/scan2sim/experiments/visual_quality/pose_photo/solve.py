"""바닥 사진 어긋남 → 모든 키프레임 자세의 평면 안 고침 (t_k, 선택: θ_k) 을 푸는 자세 그래프.
    python solve.py <measure.pkl> <out_poses_map.npy> [--yaw] [--sig_step_cm 0.3] [--split A|B] [--seed 0]
변 (모두 선형, 가중 최소제곱 + Huber 다시 가중):
  쌍 이동   : 겹친 곳 가운데 X 에서  d_ab ≈ err_b(X) - err_a(X),  err_k(X) = t_k + θ_k J (X - c_k)       (가중 = 측정 공분산 + 모형 잡음)
  쌍 회전   : (--yaw) 겹친 곳 안 작은 창들의 이동이 자리에 따라 도는 양 ω_ab ≈ θ_b - θ_a
  주행 매끈함: 이웃 키프레임 k, k+1 의 상대 움직임 보존  t_{k+1} - t_k - θ_k J (c_{k+1} - c_k) ≈ 0,  θ_{k+1} - θ_k ≈ 0
  약한 사전 : t_k ≈ 0 (20 cm), θ_k ≈ 0 (2°)  — 전체 평행 이동 · 회전 (게이지) 을 잡음
고친 자세는 poses_override.npy 와 같은 꼴 (맵 좌표, 키프레임 순서)."""
import sys, os, json, time, argparse, pickle
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as spl
import common as cm, floorlib as lib

SIG_MODEL_CM = 0.5          # 쌍마다 모형 잡음 (삼각 닫힘 중앙값 0.8 cm / √3 ≈ 0.46 cm)
SIG_ROT_MODEL_DEG = 0.15

def split_keys(keys, part, seed=0):
    keys = sorted(keys); rng = np.random.default_rng(seed); perm = rng.permutation(len(keys)); half = set(perm[:len(keys) // 2])
    A = [k for i, k in enumerate(keys) if i in half]; B = [k for i, k in enumerate(keys) if i not in half]
    return A if part == "A" else B

def pair_rotation(st, e, c_cal):
    """창들의 이동 → 평면 좌표 닮음 맞춤의 회전 ω (rad) 와 그 표준 오차. 믿을 창 6개 미만 · 퍼짐 25 cm 미만이면 None"""
    L = e["loc"]
    if len(L) == 0: return None
    SDMAX = 0.25 / lib.CM; rel = []
    for i in range(len(L)):
        if L[i, 2] <= 0: rel.append(False); continue
        Cx = np.array([[L[i, 11], L[i, 12]], [L[i, 12], L[i, 13]]]); _, sd, _ = cm.covx(Cx, L[i, 8], c_cal)
        rel.append(sd.max() <= SDMAX and L[i, 10] >= cm.GATE[2] and np.linalg.norm(L[i, 3:5] - e["d"]) < 4.9)
    rel = np.array(rel)
    if rel.sum() < 6: return None
    X = cm.texel_to_plane(st, L[rel, 0] - 0.5, L[rel, 1] - 0.5); D = cm.dtex_to_plane(L[rel, 3:5])   # 창 가운데 (wx + WIN/2 는 경계 좌표)
    x = X - X.mean(0)
    if np.sqrt((x ** 2).sum(1).mean()) < 0.25: return None
    A = np.zeros((2 * len(x), 4)); A[0::2, 0] = 1; A[1::2, 1] = 1
    A[0::2, 2] = -x[:, 1]; A[1::2, 2] = x[:, 0]          # ω J x
    A[0::2, 3] = x[:, 0]; A[1::2, 3] = x[:, 1]           # 배율 (높이 오차 몫, 버림)
    co, *_ = np.linalg.lstsq(A, D.ravel(), rcond=None); r = D.ravel() - A @ co
    s2 = float(r @ r) / max(1, len(r) - 4); cov = s2 * np.linalg.inv(A.T @ A)
    return float(co[2]), float(np.sqrt(cov[2, 2]))

def solve(st, m, P_map, keys=None, yaw=False, sig_step_cm=0.3, sig_rot_step_deg=0.05, huber=2.0, iters=10, log=print):
    g, c_cal = cm.good_pairs(m)
    E = [g[k] for k in (keys if keys is not None else g) if k in g]
    N = len(P_map); nv = 3 if yaw else 2
    Ps = np.einsum("ij,njk->nik", cm.T_scene(), P_map); c2 = cm.cam_centres_plane(st, Ps)
    F = np.diag([cm.TS, -cm.TS]); sm = SIG_MODEL_CM / 100
    rows_pair = []                   # (a, b, X, d_plane, W)
    for e in E:
        C, _, _ = cm.covx(e["Cx"], e["s2"], c_cal); Cp = F @ C @ F.T + np.eye(2) * sm ** 2
        X = cm.texel_to_plane(st, *e["cen"]); rows_pair.append((e["a"], e["b"], X, cm.dtex_to_plane(e["d"]), np.linalg.inv(Cp)))
    rows_rot = []
    if yaw:
        for e in E:
            r = pair_rotation(st, e, c_cal)
            if r is not None: rows_rot.append((e["a"], e["b"], r[0], 1.0 / (r[1] ** 2 + np.radians(SIG_ROT_MODEL_DEG) ** 2)))
    ti = lambda k: nv * k; hi = lambda k: nv * k + 2
    # 고정 변 (주행 · 사전)
    I, Jc, V, B, Wf = [], [], [], [], []; r_ = 0
    def add(cols, vals, rhs, w):
        nonlocal r_
        for c_, v_ in zip(cols, vals): I.append(r_); Jc.append(c_); V.append(v_)
        B.append(rhs); Wf.append(w); r_ += 1
    st_t = 1.0 / (sig_step_cm / 100) ** 2; st_h = 1.0 / np.radians(sig_rot_step_deg) ** 2
    for k in range(N - 1):
        dc = c2[k + 1] - c2[k]; Jd = cm.J @ dc
        for i in range(2):
            cols, vals = [ti(k + 1) + i, ti(k) + i], [1.0, -1.0]
            if yaw: cols.append(hi(k)); vals.append(-Jd[i])
            add(cols, vals, 0.0, st_t)
        if yaw: add([hi(k + 1), hi(k)], [1.0, -1.0], 0.0, st_h)
    for k in range(N):
        for i in range(2): add([ti(k) + i], [1.0], 0.0, 1.0 / 0.2 ** 2)
        if yaw: add([hi(k)], [1.0], 0.0, 1.0 / np.radians(2.0) ** 2)
    Af = sp.csr_matrix((V, (I, Jc)), shape=(r_, nv * N)); Wf = np.array(Wf); Bf = np.array(B)
    Nf = (Af.T @ sp.diags(Wf) @ Af).tocsr(); gf = Af.T @ (Wf * Bf)
    # 쌍 변: 한 쌍 = 2 줄 (이동) [+ 1 줄 (회전)]
    def pair_rows(a, b, X):
        """d ≈ G x  (2 × nv·N 의 성긴 행)"""
        rr, cc, vv = [], [], []
        for i in range(2):
            rr += [i, i]; cc += [ti(b) + i, ti(a) + i]; vv += [1.0, -1.0]
            if yaw:
                jb, ja = cm.J @ (X - c2[b]), cm.J @ (X - c2[a]); rr += [i, i]; cc += [hi(b), hi(a)]; vv += [jb[i], -ja[i]]
        return sp.csr_matrix((vv, (rr, cc)), shape=(2, nv * N))
    G = [pair_rows(a, b, X) for a, b, X, _, _ in rows_pair]
    H = [sp.csr_matrix(([1.0, -1.0], ([0, 0], [hi(b), hi(a)])), shape=(1, nv * N)) for a, b, _, _ in rows_rot]
    wp = np.ones(len(G)); wr = np.ones(len(H)); x = np.zeros(nv * N)
    for it in range(iters):
        Nm = Nf.copy(); gm = gf.copy()
        for Gi, (_, _, _, d, W), w in zip(G, rows_pair, wp): Nm = Nm + Gi.T @ sp.csr_matrix(W * w) @ Gi; gm = gm + Gi.T @ (W * w @ d)
        for Hi, (_, _, om, wv), w in zip(H, rows_rot, wr): Nm = Nm + Hi.T @ Hi * (wv * w); gm = gm + Hi.T.toarray()[:, 0] * (wv * w * om)
        x = spl.spsolve(Nm.tocsc(), gm)
        for j, (Gi, (_, _, _, d, W)) in enumerate(zip(G, rows_pair)):
            r = d - Gi @ x; mh = float(np.sqrt(r @ W @ r)); wp[j] = 1.0 if mh <= huber else huber / mh
        for j, (Hi, (_, _, om, wv)) in enumerate(zip(H, rows_rot)):
            r = om - float((Hi @ x)[0]); mh = abs(r) * np.sqrt(wv); wr[j] = 1.0 if mh <= huber else huber / mh
    t = x.reshape(N, nv)[:, :2]; th = x.reshape(N, nv)[:, 2] if yaw else np.zeros(N)
    res = np.array([np.linalg.norm(d - Gi @ x) for Gi, (_, _, _, d, _) in zip(G, rows_pair)]) * 100
    info = dict(pairs=len(G), rot_edges=len(H), downweighted=int((wp < 0.999).sum()), rot_downweighted=int((wr < 0.999).sum()),
                fit_res=cm.stats_cm(res), c_cal=c_cal, yaw=yaw, sig_step_cm=sig_step_cm, sig_rot_step_deg=sig_rot_step_deg,
                t_abs_cm=cm.stats_cm(np.linalg.norm(t, axis=1) * 100), th_abs_deg=dict(med=float(np.degrees(np.median(np.abs(th)))), max=float(np.degrees(np.abs(th).max()))))
    log(json.dumps(info, ensure_ascii=False))
    return t, th, info

def predict(st, P_map, t, th, e):
    """보정 뒤 이 쌍에 남을 것으로 예상되는 이동 (m, 평면)"""
    Ps = np.einsum("ij,njk->nik", cm.T_scene(), P_map[[e["a"], e["b"]]]); c2 = cm.cam_centres_plane(st, Ps)
    X = cm.texel_to_plane(st, *e["cen"]); a, b = e["a"], e["b"]
    return cm.dtex_to_plane(e["d"]) - ((t[b] + th[b] * cm.J @ (X - c2[1])) - (t[a] + th[a] * cm.J @ (X - c2[0])))

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("meas"); ap.add_argument("out"); ap.add_argument("--yaw", action="store_true")
    ap.add_argument("--sig_step_cm", type=float, default=0.3); ap.add_argument("--sig_rot_step_deg", type=float, default=0.05)
    ap.add_argument("--split", default=None); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--poses", default=None)
    a = ap.parse_args(); t0 = time.time()
    st = lib.load(); m = pickle.load(open(a.meas, "rb")); P = np.load(a.poses) if a.poses else cm.poses_current()
    g, _ = cm.good_pairs(m); keys = split_keys(list(g), a.split, a.seed) if a.split else None
    t, th, info = solve(st, m, P, keys, a.yaw, a.sig_step_cm, a.sig_rot_step_deg)
    Pm, _ = cm.apply_correction(st, P, t, th); np.save(a.out, Pm)
    np.savez(os.path.splitext(a.out)[0] + "_corr.npz", t=t, th=th, keys=np.array(keys if keys else list(g)))
    print(f"wrote {a.out}  {time.time() - t0:.1f}s")
