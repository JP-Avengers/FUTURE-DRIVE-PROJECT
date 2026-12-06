"""Prior-regularised point-to-plane (+ optional colour) ICP between fragments, and a robust (line-process) pose graph over fragments.
Twists are 6-vectors (rotation w, translation v) acting on MAP coordinates: x -> x + w x x + v (first order), i.e. T = exp([w, v])."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

def exp6(x):
    T = np.eye(4); T[:3, :3] = Rot.from_rotvec(x[:3]).as_matrix(); T[:3, 3] = x[3:]; return T
def log6(T):
    return np.concatenate([Rot.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])
def shift_twist(c):
    """A (6x6) with x_about_c = A @ x_about_origin  (rotation same, translation of the point c: v_c = v + w x c)"""
    A = np.eye(6); cx = np.array([[0, -c[2], c[1]], [c[2], 0, -c[0]], [-c[1], c[0], 0]]); A[3:, :3] = -cx; return A

class Cloud:
    def __init__(self, X, N, I=None, G=None):
        self.X, self.N, self.I, self.G = X.astype(np.float64), N.astype(np.float64), I, G; self.tree = cKDTree(self.X)

def color_gradients(X, N, I, tree, k=12):
    """per-point intensity gradient in the tangent plane (least squares over k neighbours) - the term coloured ICP (Park et al. 2017) uses"""
    _, idx = tree.query(X, k=k + 1); idx = idx[:, 1:]
    D = X[idx] - X[:, None, :]; D -= np.einsum("nkj,nj->nk", D, N)[..., None] * N[:, None, :]           # project offsets to the tangent plane
    b = I[idx] - I[:, None]
    A = np.einsum("nki,nkj->nij", D, D) + 1e-6 * np.eye(3) + np.einsum("ni,nj->nij", N, N)                # keep the gradient in the plane
    g = np.linalg.solve(A, np.einsum("nki,nk->ni", D, b)[..., None])[..., 0]
    return g - np.einsum("ni,ni->n", g, N)[:, None] * N

def linearise(src, tgt, T, dist, ncos=0.6, k_geo=None, lam_c=0.0, max_src=None):
    """point-to-plane system of 'source moved by T' against target, about the map origin.
    -> H (6x6, sum w J^T J), g (6, sum w J r), n, stats. Unknown x moves the SOURCE: residual(x) = r + J x"""
    Xs = src.X if max_src is None or len(src.X) <= max_src else src.X[:: int(np.ceil(len(src.X) / max_src))]
    Ns = src.N if len(Xs) == len(src.X) else src.N[:: int(np.ceil(len(src.X) / max_src))]
    q = Xs @ T[:3, :3].T + T[:3, 3]; d, idx = tgt.tree.query(q, distance_upper_bound=dist); m = np.isfinite(d)
    if m.sum() < 30: return None
    q, idx = q[m], idx[m]; n = tgt.N[idx]; ns = Ns[m] @ T[:3, :3].T; ok = np.einsum("ij,ij->i", n, ns) > ncos
    if ok.sum() < 30: return None
    q, idx, n = q[ok], idx[ok], n[ok]; p = tgt.X[idx]; r = np.einsum("ij,ij->i", n, q - p)
    k = k_geo if k_geo is not None else dist * 0.5; w = np.clip(1 - (r / k) ** 2, 0, None) ** 2                 # Tukey biweight
    J = np.hstack([np.cross(q, n), n]); Jw = J * w[:, None]; H = Jw.T @ J; g = Jw.T @ r
    st = dict(n=int(ok.sum()), n_in=float(w.sum()), rms=float(np.sqrt((w * r * r).sum() / max(w.sum(), 1e-9))), c=q.mean(0), frac=float(ok.sum()) / len(Xs),
              Ncov=(n * w[:, None]).T @ n / max(w.sum(), 1e-9), med=float(np.median(np.abs(r))))
    if lam_c > 0 and src.I is not None and tgt.G is not None:
        Is = (src.I if len(Xs) == len(src.X) else src.I[:: int(np.ceil(len(src.X) / max_src))])[m][ok]; It = tgt.I[idx]; G = tgt.G[idx]
        # gain/offset between the two passes (auto exposure), then residual of Park et al.: I_t(p) + G.(q' - p) - I_s(q)
        a = np.polyfit(Is, It, 1) if len(Is) > 50 and Is.std() > 1e-3 else (1.0, 0.0); a = (float(np.clip(a[0], 0.5, 2.0)), a[1]) ; Isn = a[0] * Is + (It.mean() - a[0] * Is.mean())
        qp = q - r[:, None] * n; rc = It + np.einsum("ij,ij->i", G, qp - p) - Isn
        Jc = np.hstack([np.cross(q, G), G]); wc = w * np.clip(1 - (rc / 0.25) ** 2, 0, None) ** 2
        Hc = (Jc * wc[:, None]).T @ Jc; gc = (Jc * wc[:, None]).T @ rc
        st["Hc"], st["Hg"] = lam_c * Hc, H.copy(); H = H + lam_c * Hc; g = g + lam_c * gc
    return H, g, st

def icp_prior(src, tgt, T0, levels, prior_sig=(0.15, 3.0, 1.0), unit=0.04, lam_c=0.0, max_src=6000):
    """ICP that only moves along directions the data constrains: a Gaussian prior (ARKit relative pose = T0) holds the rest.
    levels = [(dist, iterations)], prior_sig = (translation m, yaw deg, roll/pitch deg), unit = information of one correspondence (1 / (n_ind sigma_d^2))
    -> T, final system (H, g about origin, stats) or None"""
    T = T0.copy(); st = None; sig_t, sig_y, sig_rp = prior_sig
    Lp = np.diag([1 / np.radians(sig_rp) ** 2, 1 / np.radians(sig_rp) ** 2, 1 / np.radians(sig_y) ** 2, 1 / sig_t ** 2, 1 / sig_t ** 2, 1 / sig_t ** 2])
    for dist, iters in levels:
        for it in range(iters):
            L = linearise(src, tgt, T, dist, lam_c=lam_c, max_src=max_src)
            if L is None: return None
            H, g, st = L; A = shift_twist(st["c"]); Ai = np.linalg.inv(A)
            Hc, gc = Ai.T @ H @ Ai, Ai.T @ g                                           # about the overlap centroid
            xt = A @ log6(T @ np.linalg.inv(T0))                                       # motion so far, about the centroid (first order)
            dx = np.linalg.solve(Hc / unit + Lp, -(gc / unit + Lp @ xt))
            T = exp6(Ai @ dx) @ T
            if np.linalg.norm(dx[:3]) < 2e-4 and np.linalg.norm(dx[3:]) < 2e-4: break
    L = linearise(src, tgt, T, levels[-1][0], lam_c=lam_c, max_src=None)
    if L is None: return None
    return T, L

# ------------------------------------------------------------------ robust pose graph (line process of Choi-Zhou-Koltun)
def solve_graph(n, odo, loops, mu=1.0, iters=30, fixed=0, x0=None, prune=0.25):
    """nodes: fragment corrections x_f (twists about the map origin, G_f = exp(x_f)).
    odo  = [(a, b, L)]        : x_b - x_a ~ 0 with information L (certain)
    loops = [(i, j, tau, L)]  : x_j - x_i ~ tau (tau = log of 'j onto i' correction), information L, switched by l_ij = (mu / (mu + chi2))^2
    First-order (linear) in the twists: corrections are a few cm / degrees. -> x (n x 6), l (per loop edge), chi2"""
    x = np.zeros((n, 6)) if x0 is None else x0.copy(); l = np.ones(len(loops)); chi = np.zeros(len(loops))
    for it in range(iters):
        H = np.zeros((6 * n, 6 * n)); b = np.zeros(6 * n)
        def add(i, j, L, tau, w):
            si, sj = slice(6 * i, 6 * i + 6), slice(6 * j, 6 * j + 6); Lw = L * w
            H[si, si] += Lw; H[sj, sj] += Lw; H[si, sj] -= Lw; H[sj, si] -= Lw; b[sj] += Lw @ tau; b[si] -= Lw @ tau
        for a, c, L in odo: add(a, c, L, np.zeros(6), 1.0)
        for e, (i, j, tau, L) in enumerate(loops): add(i, j, L, tau, l[e])
        sf = slice(6 * fixed, 6 * fixed + 6); H[sf, sf] += np.eye(6) * 1e9
        xn = np.linalg.solve(H + 1e-9 * np.eye(6 * n), b).reshape(n, 6)
        for e, (i, j, tau, L) in enumerate(loops):
            r = xn[j] - xn[i] - tau; chi[e] = r @ L @ r
        ln = (mu / (mu + chi)) ** 2; done = np.abs(xn - x).max() < 1e-5 and np.abs(ln - l).max() < 1e-3; x, l = xn, ln
        if done: break
    return x, l, chi

def odo_info(c, sig_t=0.01, sig_yaw=0.15, sig_rp=0.05, sig_z=None):
    """information of 'no relative correction between consecutive fragments' (ARKit is right over a few seconds), about the camera position c"""
    sig_z = sig_t if sig_z is None else sig_z
    L = np.diag([1 / np.radians(sig_rp) ** 2] * 2 + [1 / np.radians(sig_yaw) ** 2] + [1 / sig_t ** 2] * 2 + [1 / sig_z ** 2]); A = shift_twist(c); return A.T @ L @ A

def apply_fragments(P, t, segs, x, jumps_at=(), interp=True):
    """keyframe poses from fragment corrections: G(t) interpolated between fragment mid-times (no interpolation across a jump)"""
    N = len(P); P2 = P.copy(); G = np.array([exp6(v) for v in x])
    if not interp:
        for f, s in enumerate(segs): P2[s] = G[f] @ P[s]
        return P2
    ct = np.array([t[s].mean() for s in segs]); fid = np.zeros(N, int)
    for f, s in enumerate(segs): fid[s] = f
    # groups of fragments not separated by a jump
    grp = np.zeros(len(segs), int)
    for f in range(1, len(segs)): grp[f] = grp[f - 1] + (1 if f in set(jumps_at) else 0)
    for g in np.unique(grp):
        fs = np.nonzero(grp == g)[0]; ks = np.nonzero(np.isin(fid, fs))[0]
        if len(fs) == 1: P2[ks] = G[fs[0]] @ P[ks]; continue
        tc = np.clip(t[ks], ct[fs[0]], ct[fs[-1]]); Rk = Slerp(ct[fs], Rot.from_matrix(G[fs, :3, :3]))(tc).as_matrix(); tk = np.stack([np.interp(tc, ct[fs], G[fs, a, 3]) for a in range(3)], 1)
        P2[ks, :3, :3] = np.einsum("nij,njk->nik", Rk, P[ks, :3, :3]); P2[ks, :3, 3] = np.einsum("nij,nj->ni", Rk, P[ks, :3, 3]) + tk
    return P2
from scipy.spatial.transform import Slerp
