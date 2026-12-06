"""pipeline pieces shared by run.py and the dev scripts"""
import os, sys, time, json, numpy as np, cv2
from concurrent.futures import ThreadPoolExecutor
import pf_pairs as pp, pf_graph as pg

def eval_pairs(d, F, P, pairs, Dall, threads=4, seed=0, ratio=0.8, guided=False, gate=0.45):
    K = d["K"]
    def one(a):
        n, (i, j) = a; rng = np.random.default_rng(seed + n); Tp = pp.se3_inv(P[i]) @ P[j]
        ia, ib = pp.match_guided(F[i], F[j], Tp, gate=gate) if guided else pp.match(F[i], F[j], ratio); r = dict(i=int(i), j=int(j), nm=len(ia), ok=False)
        if len(ia) < 10: return r
        T, inl = pp.ransac(F[j]["X"][ib], F[i]["X"][ia], rng=rng)            # T: j-cam -> i-cam  (= Ti^-1 Tj)
        if T is None: return r
        Xi = F[i]["X"][ia][inl]; sv = np.sqrt(np.maximum(np.linalg.eigvalsh(np.cov(Xi.T)), 0)) if inl.sum() >= 4 else np.zeros(3)
        dT = pp.se3_inv(Tp) @ T
        r.update(T=T, ninl=int(inl.sum()), hull=min(pp.hull_frac(F[i]["xy"][ia][inl]), pp.hull_frac(F[j]["xy"][ib][inl])), spread=float(sv[1]), rel_spread=float(sv[1] / max(np.median(Xi[:, 2]), 0.1)),
                 dt=float(np.linalg.norm(dT[:3, 3])), dang=float(pp.rot_angle_deg(dT[:3, :3])))
        if r["ninl"] < 10: return r
        a1 = pp.dense_check(Dall[j], Dall[i], T, K); a2 = pp.dense_check(Dall[i], Dall[j], pp.se3_inv(T), K)
        r.update(ov=min(a1["ov"], a2["ov"]), agree=min(a1["agree"], a2["agree"]), med=max(a1["med"], a2["med"]), Xi=Xi, Xj=F[j]["X"][ib][inl], xyi=F[i]["xy"][ia][inl], xyj=F[j]["xy"][ib][inl])
        return r
    with ThreadPoolExecutor(threads) as ex: return list(ex.map(one, enumerate(pairs)))

def accept(r, c):
    return ("ninl" in r and r["ninl"] >= c["ninl"] and r["hull"] >= c["hull"] and r.get("rel_spread", r["spread"] / 1.5) >= c["rel_spread"] and r.get("agree", 0) >= c["agree"]
            and r.get("ov", 0) >= c["ov"] and r.get("med", 9) <= c["med"] and r["dt"] <= c["dt"] and r["dang"] <= c["dang"])

CRIT = dict(ninl=12, hull=0.03, rel_spread=0.04, agree=0.55, ov=0.10, med=0.03, dt=0.6, dang=15.0)

def load_depths(d):
    return [cv2.imread(p, cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0 for p in d["fr"]["depth"]]

def odometry(P, t, q_t=0.01, q_r=np.radians(0.3), floor_t=0.002, floor_r=np.radians(0.05), skip=(1,)):
    I, J = [], []
    for s in skip: I += list(range(0, len(P) - s)); J += list(range(s, len(P)))
    I, J = np.array(I), np.array(J); dt = np.maximum(t[J] - t[I], 1e-3)
    return dict(i=I, j=J, Z=pp.se3_inv(P[I]) @ P[J], L=pg.diag_L(np.sqrt(floor_t ** 2 + q_t ** 2 * dt), np.sqrt(floor_r ** 2 + q_r ** 2 * dt)))

import pf_refine as rf
def refine_pairs(d, F, acc, Dall, threads=4, **kw):
    """sparse+dense refinement of accepted pairs -> list of dict(i, j, T, H, stats) (None where refinement failed / moved too far)"""
    K = d["K"]
    def one(r):
        i, j = r["i"], r["j"]; fi = dict(xy=r["xyi"].astype(float), X=r["Xi"].astype(float)); fj = dict(xy=r["xyj"].astype(float), X=r["Xj"].astype(float))
        T, H, st = rf.refine(r["T"], fi, fj, d["Kfull"][i] * 0.5, d["Kfull"][j] * 0.5, Dall[i], Dall[j], K, **kw)
        if T is None: return None
        a1 = pp.dense_check(Dall[j], Dall[i], T, K); a2 = pp.dense_check(Dall[i], Dall[j], pp.se3_inv(T), K)
        return dict(i=i, j=j, T=T, H=H, st=st, ov=min(a1["ov"], a2["ov"]), agree=min(a1["agree"], a2["agree"]), med=max(a1["med"], a2["med"]), ninl=r["ninl"], T0=r["T"])
    with ThreadPoolExecutor(threads) as ex: return list(ex.map(one, acc))

def dense_pairs(d, P, pairs, Dall, threads=4, crit=dict(agree=0.75, ov=0.3, med=0.015), **kw):
    """dense-only (point-to-plane) loop edges, started from the current poses P. -> list of dict(i, j, T, H, ...) for the pairs that end up agreeing"""
    K = d["K"]; e0 = dict(xy=np.zeros((0, 2)), X=np.zeros((0, 3)))
    def one(a):
        i, j = a; T0 = pp.se3_inv(P[i]) @ P[j]
        T, H, st = rf.refine(T0, e0, e0, None, None, Dall[i], Dall[j], K, use_feat=False, **kw)
        if T is None: return None
        a1 = pp.dense_check(Dall[j], Dall[i], T, K); a2 = pp.dense_check(Dall[i], Dall[j], pp.se3_inv(T), K)
        r = dict(i=int(i), j=int(j), T=T, H=H, st=st, ov=min(a1["ov"], a2["ov"]), agree=min(a1["agree"], a2["agree"]), med=max(a1["med"], a2["med"]), T0=T0)
        return r if (r["agree"] >= crit["agree"] and r["ov"] >= crit["ov"] and r["med"] <= crit["med"]) else None
    with ThreadPoolExecutor(threads) as ex: return [r for r in ex.map(one, pairs) if r is not None]

def solve(d, P_init, odo, E, phi=9.0, sg=np.radians(1.0), ft=0.005, frr=np.radians(0.2), log=None):
    loops = dict(i=np.array([e["i"] for e in E]), j=np.array([e["j"] for e in E]), Z=np.array([e["T"] for e in E]), L=np.array([pg.sqrt_info(e["H"], ft, frr) for e in E]))
    T, info = pg.optimise(P_init, odo, loops, grav=dict(sg=sg), phi=phi, log=log); return pg.yaw_align(T, d["P_fix"]), info
