"""바닥 사진끼리의 어긋남 재기 (스크래치 harness 의 m1.py 쌍 측정 부분과 같은 계산; 이음매 측정은 뺌).
    python measure.py <out.pkl> [poses_map.npy]
poses_map.npy (맵 좌표, 키프레임 순서, poses_override.npy 와 같은 꼴) 를 주면 state 의 자세를 그것으로 바꿔 사진을 바닥에 다시 펴서 잼.
안 주면 state.pkl 에 들어 있는 자세 그대로 (= prep.py 가 읽은 지금 자세)."""
import sys, os, time, itertools, pickle
import numpy as np
import common as cm, floorlib as lib

def run(out, poses=None, st=None, keys=None, windows=True, log=print):
    st = st or lib.load(); t0 = time.time()
    if poses is not None:
        Ps = np.einsum("ij,njk->nik", cm.T_scene(), poses)
        dif = max(float(np.abs(Ps[k] - st["cam"]["T"][k]).max()) for k in st["cam"]["T"])
        for k in list(st["cam"]["T"]): st["cam"]["T"][k] = Ps[k]
        log(f"poses replaced; max |new - old| entry {dif:.4f}")
    ALL = st["all"] if keys is None else keys
    R = {}
    for k in ALL: R[k] = lib.prep_rect(lib.rect(st, k)); R[k].pop("rgb")
    log(f"rectified {len(R)} {time.time() - t0:.1f}s")
    WIN = 48

    def full(ra, rb):
        c = lib.crop2(ra, rb, "bpc", "mc", 2)
        if c is None: return None
        a, ma, b, mb, _ = c
        if (ma & mb).sum() < 300: return None
        s, pk, pk2, edge, _ = lib.coarse_ncc(a, ma, b, mb, R=40)
        a, ma, b, mb, (X0, Y0) = lib.crop2(ra, rb, "bp", "me", 1)
        o = lib.gn(a, ma, b, mb, (2.0 * s[0], 2.0 * s[1]), iters=40, maxdev=8.0)
        o.update(coarse=(int(s[0]), int(s[1])), pk=pk, pk2=pk2, edge=edge, X0=X0, Y0=Y0)
        return o
    pairs = []
    for a_, b_ in itertools.combinations(ALL, 2):
        ra, rb = R[a_], R[b_]
        c = lib.crop2(ra, rb, "bp", "me", 1)
        if c is None: continue
        a, ma, b, mb, (X0, Y0) = c; both = ma & mb; n = int(both.sum())
        if n < 20000: continue
        o = full(ra, rb)
        if o is None: continue
        e = dict(a=a_, b=b_, n=n, **{k: o[k] for k in ("ok", "d", "JtJ", "Cx", "s2", "N", "ncc", "coarse", "pk", "pk2", "edge", "it")})
        jj, ii = np.nonzero(both); e["cen"] = (X0 + ii.mean(), Y0 + jj.mean()); e["ext"] = (float(ii.std()), float(jj.std()))
        e["half"] = (False, np.zeros(2), np.zeros(2)); e["loc"] = np.zeros((0, 14))
        if o["ok"]:
            CB = 24; h, w = a.shape; yy, xx = np.mgrid[0:h, 0:w]; cbm = (((yy + Y0) // CB + (xx + X0) // CB) % 2) == 0
            h1, h2 = lib.gn(a, ma, b, mb, o["d"], sub=cbm), lib.gn(a, ma, b, mb, o["d"], sub=~cbm)
            e["half"] = (h1["ok"] and h2["ok"], h1["d"], h2["d"])
            if windows:
                P = 8; d = o["d"]; di = np.round(d).astype(int); L = []
                bp_, mp_ = np.pad(b, P), np.pad(mb, P)
                for wy in range((Y0 // WIN) * WIN, Y0 + h, WIN):
                    for wx in range((X0 // WIN) * WIN, X0 + w, WIN):
                        y0, x0 = wy - Y0, wx - X0
                        if y0 < 0 or x0 < 0 or y0 + WIN > h or x0 + WIN > w: continue
                        if both[y0:y0 + WIN, x0:x0 + WIN].sum() < 0.6 * WIN * WIN: continue
                        by0, bx0 = y0 + di[1], x0 + di[0]
                        if by0 < 0 or bx0 < 0 or by0 + WIN + 2 * P > h + 2 * P or bx0 + WIN + 2 * P > w + 2 * P: continue
                        bw, mw = bp_[by0:by0 + WIN + 2 * P, bx0:bx0 + WIN + 2 * P], mp_[by0:by0 + WIN + 2 * P, bx0:bx0 + WIN + 2 * P]
                        if bw.shape != (WIN + 2 * P, WIN + 2 * P): continue
                        l = lib.gn(a[y0:y0 + WIN, x0:x0 + WIN], ma[y0:y0 + WIN, x0:x0 + WIN], bw, mw, d - di, P=P, maxdev=5.0, minN=int(0.5 * WIN * WIN))
                        L.append((wx + WIN / 2, wy + WIN / 2, l["ok"], l["d"][0] + di[0], l["d"][1] + di[1], l["JtJ"][0, 0], l["JtJ"][0, 1], l["JtJ"][1, 1], l["s2"], l["N"], l["ncc"], l["Cx"][0, 0], l["Cx"][0, 1], l["Cx"][1, 1]))
                e["loc"] = np.array(L, np.float64).reshape(-1, 14)
        pairs.append(e)
    log(f"pairs {len(pairs)} ok {sum(e['ok'] for e in pairs)} {time.time() - t0:.1f}s")
    res = dict(pairs=pairs, WIN=WIN, secs=time.time() - t0)
    if out: pickle.dump(res, open(out, "wb"))
    return res

if __name__ == "__main__":
    run(sys.argv[1], np.load(sys.argv[2]) if len(sys.argv) > 2 else None)
