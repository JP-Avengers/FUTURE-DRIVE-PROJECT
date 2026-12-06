s = open("pfeat.py", encoding="utf-8").read()
s = s.replace('desc=(np.concatenate([f["desc"] for f in F]) * 255).astype(np.uint8)', 'desc=np.round(np.concatenate([f["desc"] for f in F]) * 255).astype(np.uint8)')
s = s.replace('''    F = [dict(xy=z["xy"][a:b], X=z["X"][a:b], desc=z["desc"][a:b].astype(np.float32) / 255, size=z["size"][a:b]) for a, b in zip(o[:-1], o[1:])]''',
'''    D = z["desc"].astype(np.float32); D /= np.maximum(np.linalg.norm(D, axis=1, keepdims=True), 1e-6)      # 8-bit storage: back to unit length
    F = [dict(xy=z["xy"][a:b], X=z["X"][a:b], desc=D[a:b], size=z["size"][a:b]) for a, b in zip(o[:-1], o[1:])]''')
# threaded loop_edges
a = s.index("def loop_edges("); b = s.index("# ───────────────────────── jumps in the ARKit track")
new = '''def loop_edges(d, A, F, dn, pairs, P, seed=0, min_inl=12, max_prior_t=1.0, max_prior_deg=15.0, min_agree=250, min_agree_frac=0.85,
               max_feat_rms=3.5, gate=0.75, workers=3, log=print):
    """run stages 4-5 on every candidate pair -> list of accepted edges dict(a, b (anchor idx), i, j (keyframe idx), T (j -> i), info, stats)
    and a counter of why pairs were rejected"""
    why = dict(few_matches=0, ransac=0, spread=0, prior=0, refine=0, dense=0, feat_rms=0, accepted=0); t0 = time.time()

    def one(n):
        a, b = pairs[n]; rng = np.random.default_rng([seed, n]); Tp = inv(P[A[a]]) @ P[A[b]]
        m = match_desc(F[a]["desc"], F[b]["desc"], Xa=F[a]["X"], Xb=F[b]["X"], Tp=Tp.astype(np.float32) if gate else None, gate=gate or 1.0)
        if len(m) < min_inl: return "few_matches"
        Xa, Xb = F[a]["X"][m[:, 0]].astype(np.float64), F[b]["X"][m[:, 1]].astype(np.float64)
        r = ransac_rigid(Xa, Xb, rng, min_inl=min_inl)
        if r is None: return "ransac"
        T, inl = r
        ok, s2, area = spread_ok(Xa[inl], F[a]["xy"][m[inl, 0]]); ok2, s2b, areab = spread_ok(Xb[inl], F[b]["xy"][m[inl, 1]])
        if not (ok and ok2): return "spread"
        c = Xb[inl].mean(0)
        dpos = float(np.linalg.norm(T[:3, :3] @ c + T[:3, 3] - (Tp[:3, :3] @ c + Tp[:3, 3]))); dang = float(rot_deg(T[:3, :3].T @ Tp[:3, :3]))
        if dpos > max_prior_t or dang > max_prior_deg: return "prior"
        rv = refine_verify(dn, a, b, T, Xa[inl], Xb[inl])
        if rv is None: return "refine"
        st = rv["st"]
        if st["n_agree"] < min_agree or st["agree_frac"] < min_agree_frac: return "dense"
        if st["feat_rms_cm"] > max_feat_rms: return "feat_rms"
        st.update(matches=int(len(m)), inliers=int(inl.sum()), sigma2=round(s2, 3), area=round(float(min(area, areab)), 3), prior_dpos_cm=round(100 * dpos, 1), prior_ddeg=round(dang, 2),
                  centroid_z=float(c[2]), refine_shift_cm=round(100 * float(np.linalg.norm(rv["T"][:3, :3] @ c + rv["T"][:3, 3] - (T[:3, :3] @ c + T[:3, 3]))), 2))
        return dict(a=int(a), b=int(b), i=int(A[a]), j=int(A[b]), T=rv["T"], T_feat=T, info=rv["info"], st=st, m=m[inl])
    with ThreadPoolExecutor(workers) as ex: R = list(ex.map(one, range(len(pairs))))
    out = []
    for r in R:
        if isinstance(r, str): why[r] += 1
        else: why["accepted"] += 1; out.append(r)
    log(f"loop edges: {len(pairs)} candidate pairs -> {len(out)} accepted  {why}  {time.time() - t0:.0f}s")
    return out, why


'''
s = s[:a] + new + s[b:]
open("pfeat.py", "w", encoding="utf-8").write(s)
