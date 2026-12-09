"""판끼리 만나는 선(벽–바닥 · 벽–천장 · 벽–벽)까지 판을 늘일 띠 찾기 — 모양만(굽기는 vt_photobake.py 가 함).
find_strips(src, res) → [dict(o, u, v, W, H, n, mask, info)]  (mask: 1 cm 칸, 줄 0 = v 큰 쪽 — vt_photobake.rect_points 와 같은 꼴)
사용자: "그냥 늘이는 것보다 늘이고 위에 굽던가 사진을 넣던가 해야 하는 거 아닌가" → 띠에도 사진을 구움.
 구조 판(벽 · 바닥 · 천장, 0.5 m² 넘게)마다 자기 평면 좌표로 1 cm 칸 그림. 거의 직각(75° 넘게)인 두 판 A · B 의 평면이 만나는 선을 구하고,
 선을 따라 1 cm 마다: A 의 가장자리가 선에서 0.5 ~ 15 cm 모자라고, B 도 그 자리에서 선 15 cm 안까지 와 있으면 → A 를 선까지(+ 선 너머 2 cm, B 뒤로 숨게) 늘임.
 A 안쪽으로 3 cm 겹침(이음매 없게). 띠는 A 판보다 2 mm 뒤(겹친 곳은 A 가 앞). 10 cm 안 되는 토막은 버리고 10 cm 안 되는 끊김은 이음."""
import os, numpy as np, cv2

GAP, BEYOND, INTO, PXJ = 0.15, 0.02, 0.03, 0.01


def _sheets(src, res):
    S = []
    for k, s in enumerate(res["sheets"]):
        kind = s.get("kind"); n = np.array(s.get("n", [0, 0, 0]), float)
        if kind not in ("wall", "horiz", "photobake_ceiling") or s.get("area", 0) < 0.5 or np.linalg.norm(n) < 0.5: continue
        p = os.path.join(src, f"sheet_{k:03d}.npz")
        if not os.path.exists(p): continue
        d = np.load(p); V, F = d["v"].astype(np.float64), d["f"]
        if len(F) == 0: continue
        n = n / np.linalg.norm(n); da = float(np.median(V @ n))
        if np.abs(V @ n - da).max() > 0.02: continue                                                     # 평면이 아닌 판(상자 등)
        e1 = np.cross(n, [0, 0, 1.0]) if abs(n[2]) < 0.9 else np.array([1.0, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
        X2 = np.c_[V @ e1, V @ e2]; lo = X2.min(0) - 0.05; hi = X2.max(0) + 0.05; nx, ny = np.ceil((hi - lo) / PXJ).astype(int) + 1
        if nx * ny > 6e7: continue
        m = np.zeros((ny, nx), np.uint8); pts = np.round((X2 - lo) / PXJ * 16).astype(np.int32); cv2.fillPoly(m, list(pts[F]), 1, shift=4)
        m = m > 0; band = m & ~(cv2.erode(m.astype(np.uint8), np.ones((13, 13), np.uint8)) > 0); jj, ii = np.nonzero(band)          # 가장자리 6 cm 띠의 칸만(복도 천장은 칸이 1,600만 개)
        jm, im = np.nonzero(m); S.append(dict(k=k, kind=kind, n=n, d=da, e1=e1, e2=e2, lo=lo, c2=lo + (np.c_[ii, jj] + 0.5) * PXJ, ctr=lo + (np.array([im.mean(), jm.mean()]) + 0.5) * PXJ, bb=(V.min(0), V.max(0))))
    return S


def _edge(A, x0, L):
    """A 의 칸들을 선(점 x0, 방향 L)에 대해 (t: 선을 따라, s: A 평면 안에서 선과 수직 · A 쪽이 +) → 1 cm t 칸마다 가장 작은 s 와 칸 범위, A 쪽 방향(3D)"""
    c2 = A["c2"]; p2 = np.array([x0 @ A["e1"], x0 @ A["e2"]]); l2 = np.array([L @ A["e1"], L @ A["e2"]]); l2 /= np.linalg.norm(l2)
    m2 = np.array([-l2[1], l2[0]])
    if (A["ctr"] - p2) @ m2 < 0: m2 = -m2
    s = (c2 - p2) @ m2
    t = (c2 - p2) @ l2; return t, s, m2[0] * A["e1"] + m2[1] * A["e2"]


def find_strips(src, res, log=print):
    S = _sheets(src, res); out = []; tot = 0.0
    for A in S:
        for B in S:
            if A is B or abs(A["n"] @ B["n"]) > 0.26 or np.any(A["bb"][0] > B["bb"][1] + 0.2) or np.any(B["bb"][0] > A["bb"][1] + 0.2): continue
            L = np.cross(A["n"], B["n"]); L /= np.linalg.norm(L); x0 = np.linalg.solve(np.vstack([A["n"], B["n"], L]), [A["d"], B["d"], 0.0])
            ta, sa, mA = _edge(A, x0, L); tb, sb, _ = _edge(B, x0, L)
            near_a = (sa > -BEYOND) & (sa < GAP + 0.05); near_b = np.abs(sb) <= GAP
            if near_a.sum() < 10 or near_b.sum() < 10: continue
            t0 = np.floor(min(ta[near_a].min(), tb[near_b].min()) / PXJ).astype(int); t1 = np.ceil(max(ta[near_a].max(), tb[near_b].max()) / PXJ).astype(int); nb = t1 - t0 + 1
            if nb <= 0 or nb > 20000: continue
            da = np.full(nb, np.inf); ia = np.floor(ta[near_a] / PXJ).astype(int) - t0; np.minimum.at(da, ia, sa[near_a])
            hb = np.zeros(nb, bool); hb[np.floor(tb[near_b] / PXJ).astype(int) - t0] = True
            # A 가 그 t 에서 실제로 판으로 있는지(가장자리 바로 안쪽 5 cm 에 칸이 몰려 있는지) — 떨어진 점 하나로 늘이지 않음
            dens = np.zeros(nb); inner = near_a & (sa < np.take(da, np.clip(np.floor(ta / PXJ).astype(int) - t0, 0, nb - 1)) + 0.05); np.add.at(dens, np.floor(ta[inner] / PXJ).astype(int) - t0, 1)
            want = (da > 0.005) & (da <= GAP) & hb & (dens >= 3)
            k1 = np.ones(11, np.uint8); want = cv2.morphologyEx(want.astype(np.uint8)[None], cv2.MORPH_CLOSE, k1)[0] > 0
            n_, lab, st, _ = cv2.connectedComponentsWithStats(want.astype(np.uint8)[None], connectivity=4)
            for r in range(1, n_):
                if st[r, cv2.CC_STAT_WIDTH] < 10: continue
                b0 = st[r, cv2.CC_STAT_LEFT]; b1 = b0 + st[r, cv2.CC_STAT_WIDTH]; dd = da[b0:b1].copy(); bad = ~np.isfinite(dd) | (dd > GAP)
                if bad.all(): continue
                dd[bad] = np.interp(np.flatnonzero(bad), np.flatnonzero(~bad), dd[~bad]) if bad.any() else dd[bad]
                Hs = float(dd.max()) + INTO + BEYOND; W = (b1 - b0) * PXJ; nu, nv = b1 - b0, max(int(np.ceil(Hs / PXJ)), 2)
                sv = (np.arange(nv)[::-1] + 0.5) * Hs / nv - BEYOND                                         # 줄 0 = v 큰 쪽(A 안쪽)
                mask = sv[:, None] <= (dd + INTO)[None, :]
                o = x0 + L * ((t0 + b0) * PXJ) - mA * BEYOND + A["n"] * (-0.002)
                out.append(dict(o=o, u=L.copy(), v=mA.copy(), W=W, H=Hs, n=A["n"].copy(), mask=mask, info=dict(a=A["k"], b=B["k"], pair=f"{A['kind']}-{B['kind']}", len_m=round(W, 2), gap_cm=round(100 * float(np.median(dd)), 1))))
                tot += W
    log(f"모서리 띠 {len(out)}개 · 길이 {tot:.1f} m (" + ", ".join(f"{p} {sum(s['info']['len_m'] for s in out if s['info']['pair'] == p):.1f} m" for p in sorted({s['info']['pair'] for s in out})) + ")")
    return out


if __name__ == "__main__":
    import sys, json
    src = sys.argv[1]; r = find_strips(src, json.load(open(os.path.join(src, "result.json"), encoding="utf-8")))
    for s in sorted(r, key=lambda s: -s["info"]["len_m"])[:15]: print(s["info"])
