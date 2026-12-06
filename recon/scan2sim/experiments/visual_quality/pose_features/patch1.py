s = open("pfeat.py", encoding="utf-8").read()
old = s[s.index("def match_desc("):s.index("def _batch_kabsch")]
new = '''def match_desc(da, db, ratio=0.8, Xa=None, Xb=None, Tp=None, gate=0.75):
    """ratio test + mutual nearest neighbour.  With a pose prior Tp (b -> a) only pairs whose 3D points land within `gate` m of each other
    compete (the drift is far below that), which rescues matches on repeated texture (tiles, identical chairs) from the ratio test"""
    if len(da) < 8 or len(db) < 8: return np.zeros((0, 2), int)
    S = da @ db.T
    if Tp is not None:
        Xp = Xb @ Tp[:3, :3].T + Tp[:3, 3]; D2 = ((Xa[:, None, :] - Xp[None, :, :]) ** 2).sum(-1); S = np.where(D2 < gate * gate, S, -1.0)
    ia = np.arange(len(da)); jb = np.argmax(S, 1); best = S[ia, jb]; S2 = S.copy(); S2[ia, jb] = -1; second = S2.max(1)
    d1 = np.sqrt(np.maximum(2 - 2 * best, 0)); d2 = np.sqrt(np.maximum(2 - 2 * second, 0))
    m = (best > 0) & (d1 < ratio * d2) & (np.argmax(S, 0)[jb] == ia)                            # ratio test + mutual nearest
    return np.stack([ia[m], jb[m]], 1)


'''
s = s.replace(old, new)
s = s.replace('''        m = match_desc(F[a]["desc"], F[b]["desc"])
        if len(m) < min_inl: why["few_matches"] += 1; continue
        Xa, Xb = F[a]["X"][m[:, 0]].astype(np.float64), F[b]["X"][m[:, 1]].astype(np.float64)''',
'''        Tp = inv(P[A[a]]) @ P[A[b]]
        m = match_desc(F[a]["desc"], F[b]["desc"], Xa=F[a]["X"], Xb=F[b]["X"], Tp=Tp.astype(np.float32) if gate else None, gate=gate or 1.0)
        if len(m) < min_inl: why["few_matches"] += 1; continue
        Xa, Xb = F[a]["X"][m[:, 0]].astype(np.float64), F[b]["X"][m[:, 1]].astype(np.float64)''')
s = s.replace("        Tp = inv(P[A[a]]) @ P[A[b]]; c = Xb[inl].mean(0)", "        c = Xb[inl].mean(0)")
s = s.replace("max_feat_rms=3.5, log=print):", "max_feat_rms=3.5, gate=0.75, log=print):")
# candidates: per_cluster=None -> keep all
s = s.replace('''                if len(chosen) >= per_cluster: break''', '''                if per_cluster and len(chosen) >= per_cluster: break''')
open("pfeat.py", "w", encoding="utf-8").write(s)
