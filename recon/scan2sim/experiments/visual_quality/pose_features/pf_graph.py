"""SE(3) pose graph: sparse Gauss-Newton / LM with a robust (DCS = closed-form switchable constraints) kernel on loop edges,
ARKit odometry edges, and a per-keyframe gravity prior (roll/pitch from the IMU do not drift)."""
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as spl
from scipy.spatial.transform import Rotation as Rot

def inv(T):
    R, t = T[..., :3, :3], T[..., :3, 3]; Ti = np.zeros_like(T); Ti[..., 3, 3] = 1
    Ti[..., :3, :3] = np.swapaxes(R, -1, -2); Ti[..., :3, 3] = -np.einsum("...ji,...j->...i", R, t); return Ti

def skew(v):
    S = np.zeros(v.shape[:-1] + (3, 3)); S[..., 0, 1] = -v[..., 2]; S[..., 0, 2] = v[..., 1]; S[..., 1, 0] = v[..., 2]; S[..., 1, 2] = -v[..., 0]; S[..., 2, 0] = -v[..., 1]; S[..., 2, 1] = v[..., 0]; return S

def exp_se3(x):
    """x = (v, w): T = [Exp(w), v] (translation and rotation perturbed separately - consistent with the Jacobians below)"""
    T = np.zeros(x.shape[:-1] + (4, 4)); T[..., 3, 3] = 1; T[..., :3, :3] = Rot.from_rotvec(x[..., 3:].reshape(-1, 3)).as_matrix().reshape(x.shape[:-1] + (3, 3)); T[..., :3, 3] = x[..., :3]; return T

def edge_res(T, I, J, Z):
    """r = (t_E, rotvec R_E), E = Z^-1 Ti^-1 Tj ; Jacobians w.r.t. right perturbations T <- T * [Exp(w), v]"""
    Tij = inv(T[I]) @ T[J]; E = inv(Z) @ Tij; RE = E[:, :3, :3]
    r = np.concatenate([E[:, :3, 3], Rot.from_matrix(RE).as_rotvec()], 1)
    n = len(I); Jj = np.zeros((n, 6, 6)); Jj[:, :3, :3] = RE; Jj[:, 3:, 3:] = np.eye(3)
    # perturbing i: Ti^-1 -> [Exp(-w), -Exp(-w) v] Ti^-1 ; E changes by right-multiplying with A = Tij^-1 * d * Tij  (adjoint)
    Tji = inv(Tij); R, t = Tji[:, :3, :3], Tji[:, :3, 3]; Ad = np.zeros((n, 6, 6)); Ad[:, :3, :3] = R; Ad[:, :3, 3:] = skew(t) @ R; Ad[:, 3:, 3:] = R
    Ji = -Jj @ Ad
    return r, Ji, Jj

def sqrt_info(H, floor_t=0.005, floor_r=np.radians(0.2)):
    """information H (6x6) -> L with L^T L = (H^-1 + floor)^-1"""
    C = np.linalg.inv(H + np.eye(6) * 1e-9) + np.diag([floor_t ** 2] * 3 + [floor_r ** 2] * 3); return np.linalg.cholesky(np.linalg.inv(C)).T

def diag_L(st, sr):
    L = np.zeros((len(st), 6, 6)); 
    for a in range(3): L[:, a, a] = 1 / st; L[:, 3 + a, 3 + a] = 1 / sr
    return L

def optimise(T0, odo, loops, grav=None, iters=40, phi=9.0, robust=True, log=None, lm=1e-6, w_fixed=None):
    """T0: N x 4x4. odo / loops: dict(i, j, Z (= Ti^-1 Tj), L (E x 6x6 square-root information, residual order (v, w))).
    grav: dict(sg) -> gravity prior (keep each keyframe's up-direction, sigma rad). Keyframe 0 is held (gauge).
    -> T, info(dict with per-loop weights)"""
    T = T0.copy(); N = len(T); g0 = T0[:, 2, :3].copy()            # world up (z) in camera coordinates = third row of R
    nl = len(loops["i"]); w_loop = np.ones(nl); hist = []
    I = np.concatenate([odo["i"], loops["i"]]).astype(int); J = np.concatenate([odo["j"], loops["j"]]).astype(int); Z = np.concatenate([odo["Z"], loops["Z"]]); L = np.concatenate([odo["L"], loops["L"]])
    no = len(odo["i"]); E = len(I)
    rows = np.repeat(np.arange(6 * E).reshape(E, 6, 1), 6, axis=2).ravel()
    ci = ((6 * I[:, None, None] + np.arange(6)[None, None, :]) + np.zeros((1, 6, 1), int)).ravel(); cj = ((6 * J[:, None, None] + np.arange(6)[None, None, :]) + np.zeros((1, 6, 1), int)).ravel()
    rows_g = 6 * E + np.repeat(np.arange(3 * N).reshape(N, 3, 1), 3, axis=2).ravel(); cols_g = (6 * np.arange(N)[:, None, None] + 3 + np.arange(3)[None, None, :] + np.zeros((1, 3, 1), int)).ravel()
    for it in range(iters):
        r, Ji, Jj = edge_res(T, I, J, Z); rw = np.einsum("eij,ej->ei", L, r); chi2 = (rw ** 2).sum(1); w = np.ones(E)
        if w_fixed is not None: w_loop = w_fixed; w[no:] = w_loop
        elif robust and nl:
            c = chi2[no:]; w_loop = np.where(c > phi, 2 * phi / (phi + c), 1.0); w[no:] = w_loop                # DCS scaling factor (multiplies the residual)
        A_i = (L @ Ji) * w[:, None, None]; A_j = (L @ Jj) * w[:, None, None]; b = rw * w[:, None]
        data = [A_i.ravel(), A_j.ravel()]; rr = [rows, rows]; cc = [ci, cj]; bb = [b.ravel()]; nrow = 6 * E
        if grav is not None:
            g = T[:, 2, :3]; rg = (g - g0) / grav["sg"]; Jg = skew(g) / grav["sg"]             # d(g)/dw = [g]x
            data.append(Jg.ravel()); rr.append(rows_g); cc.append(cols_g); bb.append(rg.ravel()); nrow += 3 * N
        Jm = sp.csr_matrix((np.concatenate(data), (np.concatenate(rr), np.concatenate(cc))), shape=(nrow, 6 * N)); bv = np.concatenate(bb)
        H = (Jm.T @ Jm).tocsc(); H = H + sp.identity(6 * N, format="csc") * lm; gvec = Jm.T @ bv
        H = H + sp.csc_matrix((np.full(6, 1e10), (np.arange(6), np.arange(6))), shape=H.shape)   # gauge: hold keyframe 0
        dx = spl.spsolve(H, -gvec).reshape(N, 6)
        T = T @ exp_se3(dx); cost = float((b ** 2).sum()); hist.append(cost); step = float(np.abs(dx).max())
        if log: log(f"  it {it}: cost {cost:.1f} max step {step:.5f} loops w<0.5: {(w_loop < 0.5).sum()}/{nl}")
        if step < 2e-5: break
    r, _, _ = edge_res(T, I, J, Z); chi2 = (np.einsum("eij,ej->ei", L, r) ** 2).sum(1)
    return T, dict(w_loop=w_loop, chi2_loop=chi2[no:], chi2_odo=chi2[:no], res_loop=r[no:], hist=hist, iters=it + 1)

def yaw_align(Pn, Pref):
    """global rotation about z + translation that best brings camera centres of Pn onto Pref (keeps the map frame; gravity untouched)"""
    a, b = Pn[:, :3, 3], Pref[:, :3, 3]; ma, mb = a.mean(0), b.mean(0); A, B = (a - ma)[:, :2], (b - mb)[:, :2]
    th = np.arctan2((A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0]).sum(), (A * B).sum()); G = np.eye(4); c, s_ = np.cos(th), np.sin(th); G[:2, :2] = [[c, -s_], [s_, c]]
    G[:3, 3] = mb - G[:3, :3] @ ma; return G @ Pn
