"""면과 면이 만나는 모서리: 두 판을 만나는 선까지 늘려 곧은 모서리로 (조건이 맞는 구간만). vt.py 는 그대로 두고 감싸서 씀.
조건: 판 끝에서 선까지 틈 ≤ 14 cm · 상대 면도 그 자리에 스캔 면이 있음 · 틈에 튀어나온 것이 없음(깊이) · 색이 주변과 다르면서 다른 자리 사진과 위치가 안 맞는 것이 없음.
python vt_corners.py <작업> <출력> [--dry] [--occl] [--box]      # --dry: 재기만 (판은 그대로) · --occl: 가려진 사진 걸러내기 · --box: 직육면체 면(기둥)"""
import sys, os, json, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
import numpy as np, cv2, vtc, vt
from scipy.spatial import cKDTree
job, out = sys.argv[1], sys.argv[2]; DRY = "--dry" in sys.argv
GAP, BLOCK, CELL = 0.14, 15, vt.CELL
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; FC, FN, FA = vt.face_data(V, F)
TREE, REC, STAT = {}, [], []

def qtree(q):
    if id(q) not in TREE:
        m = (FN @ q["n"] > 0.85) & (np.abs(FC @ q["n"] - q["d"]) < vt.BAND); pts = FC[m][::3]; TREE[id(q)] = cKDTree(pts) if len(pts) > 50 else None
    return TREE[id(q)]

o_classify, o_fill, o_sel = vt.classify, vt.fill_candidates, vt.select_views
# 직육면체 면 (--box): 양 끝이 직각 면과 만나는 선이고 그중 하나 이상이 바깥 모서리(기둥처럼 튀어나온 모서리)인 서 있는 면은, 선에서 선까지를 곧은 직사각형 한 장으로.
# 기둥 옆면처럼 축에서 2~3도 틀어져 스캔된 면은 원래 '기운 면' 규칙에 걸려 판이 절반만 붙었음 → 직육면체의 면이면 그 규칙을 넘김. 면들이 같은 선에서 만나므로 톱니 경계가 없음.
# 조건: 폭 0.2 ~ 2.5 m · 높이 1 m 이상 · 그 안의 85 % 이상에 스캔 면이 있음(면에서 5 cm 안) · 벗어남(95 %) ≤ 3 cm · 앞에 놓인 것 ≤ 30 % · 양 끝 선의 60 % 이상에 상대 면이 있음
BOX, BOXES, OFF, NEAR, COSMIN, REFNEAR = "--box" in sys.argv, [], vt.OFF, 0.06, 0.6, 0.14; SHADE = "--shade" in sys.argv
o_find, o_clean, o_mesh, o_bake = vt.find_planes, vt.clean_mask, vt.sheet_mesh, vt.bake
def find_planes(c, n, ar, log):
    P, th = o_find(c, n, ar, log)
    for p in P if BOX else []:                                  # 작은 벽 면(기둥 옆면 같은 것)의 깊이: 가장 흔한 깊이 대신 넓이 가중 중앙값 (틀어진 면의 한가운데)
        if p["kind"] != "wall" or p["area"] > 3.0 or any(q is not p and float(q["n"] @ p["n"]) > 0.9 and abs(q["d"] - p["d"]) < 0.09 for q in P): continue
        off = c @ p["n"] - p["d"]; m = (n @ p["n"] > 0.85) & (np.abs(off) < 0.04)
        if ar[m].sum() < 0.5: continue
        o = np.argsort(off[m]); cw = np.cumsum(ar[m][o]); p["d_peak"] = p["d"]; p["d"] = float(p["d"] + off[m][o][np.searchsorted(cw, cw[-1] / 2)])
    return P, th
def box_face(p, ch):
    e1, e2 = vt.plane_axes(p); xs = ch["x0"] + (np.arange(ch["nx"]) + .5) * CELL; ys = ch["y0"] + (np.arange(ch["ny"]) + .5) * CELL; tb = ch["tback"]
    on = np.isfinite(tb) & (np.abs(tb) <= 0.05); lines = []
    for q in ch["_planes"]:
        if q is p or q["kind"] != "wall" or abs(float(q["n"] @ p["n"])) > 0.3: continue
        t = qtree(q); a = float(q["n"] @ e1)
        if t is None or abs(a) < 0.9: continue
        xq = (q["d"] - p["d"] * float(q["n"] @ p["n"])) / a
        if not (xs[0] - CELL < xq < xs[-1] + CELL): continue
        Pl = (p["n"] * p["d"] + xq * e1)[None] + ys[:, None] * e2[None]                                               # 선 위의 점 (높이마다)
        lines.append((xq, 1.0 if a > 0 else -1.0, np.isfinite(t.query(Pl - 0.10 * p["n"], distance_upper_bound=0.08)[0]), np.isfinite(t.query(Pl + 0.10 * p["n"], distance_upper_bound=0.08)[0])))
    B = np.zeros(on.shape, bool); snap = []; seen = set(); NL = np.zeros(on.shape, bool); RN = np.zeros(on.shape, bool)
    P2 = vt.cell_points(p, ch, 0.60).astype(np.float32); t2, _, _ = SC.cast(P2.reshape(-1, 3), np.broadcast_to((-p["n"]).astype(np.float32), P2.shape).reshape(-1, 3))
    big = ch["front"] & (t2.reshape(on.shape) < 0.60 - 0.08)     # 면 앞 8 cm 넘게 나온 것만 물체. 그보다 얕은 것(모서리의 둥근 살 · 스캔이 겹쳐 생긴 두 겹)은 판이 대신함
    for xa, sa, backa, fronta in lines:                         # 바깥 모서리에서 시작: 면은 상대 면의 뒤쪽(-sa)에 있음
        for xb, sb, backb, frontb in sorted(lines, key=lambda L: abs(L[0] - xa)):
            w = (xb - xa) * -sa
            if w < 0.2 or w > 2.5: continue
            lo, hi = min(xa, xb), max(xa, xb); i0, i1 = int(np.searchsorted(xs, lo)), int(np.searchsorted(xs, hi))
            if (i0, i1) in seen or i1 - i0 < 8: break
            cov = on[:, i0:i1].mean(1) >= 0.7; lab, k = ndi.label(ndi.binary_closing(np.r_[np.zeros(10, bool), cov, np.zeros(10, bool)], iterations=10)[10:-10] | cov)
            if not k: break
            li = int(np.argmax(np.bincount(lab.ravel())[1:])) + 1; rows = np.nonzero(lab == li)[0]; j0, j1 = int(rows.min()), int(rows.max()) + 1
            endb = backb if sb * (0.5 * (lo + hi) - xb) < 0 else frontb                                                  # 저쪽 끝: 바깥 모서리면 우리 면 뒤, 안쪽 모서리면 우리 면 앞에 상대 면이 있어야 함
            va, vb = float(backa[j0:j1].mean()), float(endb[j0:j1].mean())
            if vb < 0.6: continue                               # 이 선은 이 높이에서 면이 없음 → 더 먼 선을 봄
            seen.add((i0, i1)); R = (slice(j0, j1), slice(i0, i1)); t = np.abs(tb[R][on[R]])
            st = dict(n=np.round(p["n"], 2).tolist(), center=np.round(p["n"] * p["d"] + 0.5 * (lo + hi) * e1 + 0.5 * (ys[j0] + ys[j1 - 1]) * e2, 2).tolist(), width=round(hi - lo, 2), height=round((j1 - j0) * CELL, 2),
                      convex_ends=1 + int(sb * (0.5 * (lo + hi) - xb) < 0), cover=round(float(on[R].mean()), 2), p95_cm=round(100 * float(np.percentile(t, 95)), 1) if len(t) else None, front=round(float(big[R].mean()), 2),
                      line_a=round(va, 2), line_b=round(vb, 2), had_sheet=round(float(ch["sup"][R].mean()), 2), d_moved_cm=round(100 * (p["d"] - p.get("d_peak", p["d"])), 1))
            why = None
            if (j1 - j0) * CELL < 1.0: why = "높이 1 m 미만"
            elif va < 0.6: why = "바깥 모서리 선에 상대 면이 적음"
            elif st["cover"] < 0.85: why = "스캔 면이 적음"
            elif st["p95_cm"] > 3.0: why = "평평하지 않음"
            elif st["front"] > 0.30: why = "앞에 놓인 것이 많음"               # 앞에 놓인 것은 원래 방식대로 그 자리만 판에서 빠짐 (판 전체를 한 장으로 바꾸는 vt_panels 의 8 % 와 다름)
            st["ok"] = why is None; st["why"] = why; BOXES.append(st)
            if why is None and not DRY:
                B[R] = True; snap += [(xa, sa, ys[j0] - CELL, ys[j1 - 1] + CELL), (xb, sb, ys[j0] - CELL, ys[j1 - 1] + CELL)]
                for xc in [xa] + ([xb] if st["convex_ends"] == 2 else []): NL[j0:j1, i0:i1] |= (np.abs(xs[i0:i1] - xc) < NEAR)[None, :]; RN[j0:j1, i0:i1] |= (np.abs(xs[i0:i1] - xc) < REFNEAR)[None, :]
            break
    ch["box"], ch["box_snap"], ch["box_near"], ch["box_front"], ch["box_refnear"] = B, snap, NL, big, RN
    return B
def clean_mask(ch):
    o_clean(ch); B = ch.get("box")
    if B is not None and B.any():
        zb = ndi.binary_dilation(ch["box_front"], iterations=3); ch["zone"] = np.where(B, zb, ch["zone"]); B = B & ~zb
        ch["box"] = B; ch["box_near"] = ch["box_near"] & B; ch["sup"] = ch["sup"] | B; ch["fmode"] = np.where(B, 0, ch["fmode"]).astype(np.uint8)
def bake(p, ch, cam, photos, small_cache):
    RN = ch.get("box_refnear")
    if RN is not None and RN.any():                             # 바깥 모서리 옆 14 cm 의 기준 색: 원래 메쉬 색은 옆면의 색이 섞여 있음(이 기둥에서 재 보니 모서리에서 11 ~ 13 cm 까지) → 같은 높이의 면 안쪽 색을 가로로 이어 붙임.
        ref = ch["ref"].copy(); m = (ch["sup"] & ~RN).astype(np.float32); todo = RN.copy()   # 굽는 쪽은 사진의 넓은 밝기를 이 기준 색에 맞추므로, 여기가 틀리면 사진을 입혀도 모서리로 갈수록 밝아짐(어두워짐)
        for sx in (4.0, 10.0):
            den = cv2.GaussianBlur(m, (0, 0), sx, sigmaY=1.5); bl = cv2.GaussianBlur(ch["ref"] * m[..., None], (0, 0), sx, sigmaY=1.5) / np.maximum(den, 1e-4)[..., None]; t = todo & (den > 0.05); ref[t] = bl[t]; todo &= ~t
        ch["ref"] = ref
    B0 = ch.get("box")
    if SHADE and B0 is not None and B0.any():                   # (--shade) 직육면체 면의 음영은 그 면을 가장 많이 덮은 사진 한 장의 것을 따름: 메쉬 색에서는 밝기 수준(숫자 하나)만 가져옴.
        lab = ch["label"]; ks, cnt = np.unique(lab[B0 & (lab >= 0)], return_counts=True)      # 원래는 넓은 밝기 변화까지 메쉬 색을 따르는데, 메쉬 색은 여러 장을 평균한 것이라 면 안의 자연스러운 변화가 거의 없음
        if len(ks) and cnt.max() >= 0.5 * B0.sum() and int(ks[cnt.argmax()]) in photos:
            k = int(ks[cnt.argmax()]); ny_, nx_ = B0.shape; Ww, Hh = nx_ * vt.TPC, ny_ * vt.TPC
            L = vtc.srgb2lin(cv2.resize(vt.warp(photos[k], vt.homography(p, ch, cam["T"][k], cam["Kf"][k]), (Ww, Hh), (0, 0, Ww, Hh)), (nx_, ny_), interpolation=cv2.INTER_AREA)[::-1].astype(np.float32) / 255)
            ok = ch["valid"][k] & B0; Lb, den = vt.nblur(L, ok, 2.0); m = ok & ~ch["box_refnear"]
            if m.sum() >= 200:
                g = np.median((ch["ref"][m] + 2e-3) / (Lb[m] + 2e-3), axis=0); t = B0 & (den > 0.3); ref = ch["ref"].copy(); ref[t] = (Lb * g)[t]; rat = np.clip((Lb * g + 2e-3) / (ch["ref"] + 2e-3), 0.4, 2.5); todo = B0 & ~t
                for sg in (3.0, 10.0, 30.0):                    # 그 사진이 못 본 칸(가려진 곳)은 메쉬 색의 변화는 두고 밝기만 옆에 맞춤 → 경계에 띠가 생기지 않게
                    R_, d_ = vt.nblur(rat, t, sg); u = todo & (d_ > 0.02); ref[u] = (ch["ref"] * R_)[u]; todo &= ~u
                ch["ref"] = ref; ch["shade_photo"] = k
    r = o_bake(p, ch, cam, photos, small_cache); B = ch.get("box")
    if B is not None and B.any() and not ch["rolled_back"]:
        # 사진이 없는 칸(모서리 옆 · 가려진 곳 · 판 끝)은 원래 메쉬 색으로 채워지는데, 사진으로 구운 칸과 밝기가 달라 경계에 띠가 보였음.
        # → 메쉬 색의 자리마다 다른 변화(모서리로 갈수록 어두워지는 음영)는 그대로 두고, 밝기만 바로 옆의 구운 색에 맞춤 (옆 칸의 '구운 색 ÷ 메쉬 색' 비율을 이어 받아 곱함)
        Rd = ndi.binary_dilation(B, iterations=3); src = ndi.binary_erosion(ch["label"] >= 0, iterations=2) & Rd; tgt = Rd & ~src
        if src.any() and tgt.any():
            Hh, Ww = ch["tex"].shape[:2]; up = lambda m: cv2.resize(m[::-1].astype(np.float32), (Ww, Hh), interpolation=cv2.INTER_NEAREST)
            sheet = ch["sup"] | (ch["fmode"] > 0); ref = ch["ref"].copy(); filled = sheet.copy()
            for sg in (1.5, 4.0, 12.0):                         # 판 밖의 칸은 판 안의 메쉬 색을 이어 붙임 (굽는 쪽과 같은 방식)
                e_, den_ = vt.nblur(ch["ref"], sheet, sg); m_ = ~filled & (den_ > 0.02); ref[m_] = e_[m_]; filled |= m_
            ref = np.clip(cv2.resize(ref[::-1], (Ww, Hh), interpolation=cv2.INTER_LINEAR), 0, None); tex = vtc.srgb2lin(ch["tex"].astype(np.float32) / 255)
            ms, mt = up(src), up(tgt); rat = np.clip((tex + 2e-3) / (ref + 2e-3), 0.4, 2.5); R_ = np.ones_like(rat); done = np.zeros(ms.shape, bool)
            for sg in (8, 24, 72):
                num = cv2.GaussianBlur(rat * ms[..., None], (0, 0), sg); den = cv2.GaussianBlur(ms, (0, 0), sg); m_ = ~done & (den > 0.02); R_[m_] = (num / np.maximum(den, 1e-4)[..., None])[m_]; done |= m_
            w = cv2.GaussianBlur(mt * done, (0, 0), 2.0)[..., None]; ch["tex"] = (np.clip(vtc.lin2srgb(tex * (1 - w) + ref * R_ * w), 0, 1) * 255 + .5).astype(np.uint8)
    return r
def sheet_mesh(p, ch):
    sm = o_mesh(p, ch)
    if sm is None or not ch.get("box_snap"): return sm
    v, f, uv = sm[0].copy(), sm[1], sm[2].copy(); e1, e2 = vt.plane_axes(p); x, y = v @ e1, v @ e2
    for xq, sg, y0, y1 in ch["box_snap"]:                       # 판의 끝을 모서리 선에 정확히 (상대 판도 면 앞으로 OFF 만큼 나와 있으므로 그만큼 더)
        m = (np.abs(x - xq) < 0.035) & (y > y0) & (y < y1); dx = xq + OFF * sg - x[m]
        v[m] += (dx[:, None] * e1[None]).astype(np.float32); uv[m, 0] += (dx / (ch["nx"] * CELL)).astype(np.float32)
    return v, f, uv
vt.find_planes, vt.clean_mask, vt.sheet_mesh, vt.bake = find_planes, clean_mask, sheet_mesh, bake
# 가려진 사진 걸러내기 (--occl): 카메라에서 칸까지 가는 길이 메쉬에 10 cm 넘게 앞에서 막히면 그 사진은 그 칸(과 둘레 2칸)에 쓰지 않음.
# 깊이 그림(256×192)만으로는 책장 같은 것에 가려진 것을 놓쳐, 가린 물체 너머의 밝은 벽 색이 칠해지는 일이 있었음 (책장 옆 흰 띠).
from scipy import ndimage as ndi
OCCL, RAD, OCC = "--occl" in sys.argv, 2, dict(cells=0, views=0)
SC = vtc.Scene(vtc.base_parts(G, ("Visual",))) if OCCL or "--box" in sys.argv else None
o_vp = vt.view_pass
def view_pass(p, ch, cam, vids, depth_cache, **kw):
    out, thr, seen, agree = o_vp(p, ch, cam, vids, depth_cache, **kw); NL = ch.get("box_near"); NL = NL.ravel() if NL is not None and NL.any() else None
    if not OCCL and NL is None: return out, thr, seen, agree
    X = vt.cell_points(p, ch).reshape(-1, 3).astype(np.float32); ny, nx = ch["sup"].shape; res = []; nf = p["n"].astype(np.float32)
    for k, idx, q, st in out:
        c0 = cam["T"][k][:3, 3].astype(np.float32); d = X[idx] - c0; dist = np.linalg.norm(d, axis=1)
        if NL is not None:
            keep = ~(NL[idx] & (-(d @ nf) / dist < COSMIN)); idx, q, st, d, dist = idx[keep], q[keep], st[keep], d[keep], dist[keep]
        occ = (SC.cast(c0, (d / dist[:, None]).astype(np.float32))[0] < dist - 0.10) if OCCL and len(idx) else np.zeros(len(idx), bool)
        if occ.any():
            m = np.zeros(ny * nx, bool); m[idx[occ]] = True; m = ndi.binary_dilation(m.reshape(ny, nx), iterations=RAD).ravel(); keep = ~m[idx]
            OCC["cells"] += int((~keep).sum()); OCC["views"] += 1; idx, q, st = idx[keep], q[keep], st[keep]
        if len(idx) >= 30: res.append((k, idx, q, st))
    return res, thr, seen, agree
vt.view_pass = view_pass
def classify(p, ch, scene, planes=()):
    o_classify(p, ch, scene, planes); ch["_planes"] = list(planes)
def fill_candidates(p, ch):
    base = o_fill(p, ch); ch["fillc0"] = base; X = vt.cell_points(p, ch); e1, e2 = vt.plane_axes(p); sheet0 = ch["sup"]
    cc = np.zeros(base.shape, bool); S = np.full(base.shape, np.inf, np.float32); AX = np.zeros(base.shape, np.int8)
    for q in ch["_planes"]:
        if q is p or abs(float(q["n"] @ p["n"])) > 0.3: continue
        if p["kind"] != "wall" or q["kind"] != "wall": continue                                                      # 벽 ↔ 벽 모서리만. 바닥 · 천장과 만나는 곳은 색이 달라(흰 벽 ↔ 바닥) 늘린 칸에 엉뚱한 색이 묻는 것을 확인함 → 제외
        t = qtree(q)
        if t is None: continue
        s = (X @ q["n"] - q["d"]).astype(np.float32); ax = 1 if abs(q["n"] @ e1) > abs(q["n"] @ e2) else 0            # ax = 선에 수직인 격자 축
        gap = (s >= -0.03) & (s <= GAP) & ~sheet0 & ~ch["front"]
        near = sheet0 & (s > GAP) & (s <= GAP + 0.10)                                                                # 판이 선 가까이까지 와 있는 줄만
        cand = gap & near.any(axis=ax, keepdims=True)
        if not cand.any(): continue
        jj, ii = np.nonzero(cand); Xq = X[jj, ii] - s[jj, ii][:, None] * q["n"] + 0.10 * p["n"]                      # 상대 면 위, 우리 면에서 10 cm
        dq, _ = t.query(Xq, distance_upper_bound=0.08); ok = np.isfinite(dq)
        cc[jj[ok], ii[ok]] = True; S[jj[ok], ii[ok]] = np.minimum(S[jj[ok], ii[ok]], s[jj[ok], ii[ok]]); AX[jj[ok], ii[ok]] = ax
    ch["cornerc"], ch["corner_s"], ch["corner_ax"] = cc, S, AX
    if BOX and p["kind"] == "wall": return base | cc | box_face(p, ch)
    return base | cc
def select_views(p, ch, cam, views, cache, **kw):
    cc = ch.get("cornerc"); fin = np.zeros(ch["sup"].shape, bool)
    if cc is not None and cc.any():
        cc = cc & ~ch["zone"]; tb = ch["tback"]; N = cc.size
        top = sorted(((int(cc.ravel()[idx].sum()), k) for k, idx, q, st in views), reverse=True)[:3]              # 모서리를 가장 많이 본 사진 3장
        par = np.zeros(cc.shape, np.float32); npar = 0
        for cnt, k in top:
            if cnt >= 50: par += vt.offplane(p, ch, cam, k, cache); npar += 1
        par = par / max(npar, 1); rgb = np.clip(vtc.lin2srgb(ch["ref"]), 0, 1); s = ch["corner_s"]
        for ax in (0, 1):
            m = cc & (ch["corner_ax"] == ax)
            if not m.any(): continue
            L = m.shape[1 - ax]                                                                                     # 선을 따라가는 축의 길이
            for a in range(0, L, BLOCK):
                sl = (slice(a, a + BLOCK), slice(None)) if ax == 1 else (slice(None), slice(a, a + BLOCK)); cells = m[sl]; n = int(cells.sum())
                if n < 20: continue
                t = tb[sl][cells]; prot = float((t < -0.04).mean()); hole = float((~np.isfinite(t) | (t > 0.06)).mean())
                ref_ok = cells & np.isfinite(tb[sl]) & (np.abs(tb[sl]) < 0.08)
                adj = (ch["sup"][sl]) & ~cells; col = 0.0
                if ref_ok.sum() >= 10 and adj.sum() >= 10: col = float(np.abs(np.median(rgb[sl][ref_ok], 0) - np.median(rgb[sl][adj], 0)).max())
                pf = float(par[sl][cells].mean()) if npar else 0.0
                ok = prot <= 0.15 and pf <= 0.4 and not (col > 0.12 and pf > 0.2)
                STAT.append(dict(kind=p["kind"], n=np.round(p["n"], 1).tolist(), cells=n, prot=round(prot, 2), hole=round(hole, 2), color=round(col, 3), parallax=round(pf, 2), views=npar, ok=bool(ok)))
                if ok: fin[sl] |= cells
        fm = ch["fmode"]; fm[cc & ~fin & ~ch["fillc0"]] = 0                                                         # 못 늘린 모서리 칸은 원래대로
        if DRY: fm[ch["cornerc"] & ~ch["fillc0"]] = 0; fin[:] = False
        else:
            newsup = fin & np.isfinite(tb) & (np.abs(tb) < 0.06); ch["sup"] = ch["sup"] | newsup; fm[fin & ~ch["sup"]] = 2; fm[ch["sup"]] = np.minimum(fm[ch["sup"]], 0)
        ch["fmode"] = fm
    ch["corner"] = fin; REC.append((p, ch))
    return o_sel(p, ch, cam, views, cache, **kw)
vt.classify, vt.fill_candidates, vt.select_views = classify, fill_candidates, select_views

t0 = time.time(); res = vt.run(job, out, log=lambda s: None)
# 모서리의 둥글게 뭉친 면: 두 면이 모두 그 자리를 늘렸을 때만 뺌
drop = np.load(os.path.join(out, "visual_drop.npy")); first = np.full(len(F), -1, np.int64); both = np.zeros(len(F), bool); pid = {}
for p, ch in REC:
    cor = ch.get("corner")
    if cor is None or not cor.any(): continue
    k = pid.setdefault(id(p), len(pid)); e1, e2 = vt.plane_axes(p); off = FC @ p["n"] - p["d"]; sel = np.nonzero((off > -0.03) & (off < 0.08))[0]
    i, j = np.floor((FC[sel] @ e1 - ch["x0"]) / CELL).astype(int), np.floor((FC[sel] @ e2 - ch["y0"]) / CELL).astype(int); ok = (i >= 0) & (i < ch["nx"]) & (j >= 0) & (j < ch["ny"])
    f = sel[ok][cor[j[ok], i[ok]]]; a = first[f]; both[f[(a != -1) & (a != k)]] = True; first[f[a == -1]] = k
extra = both & ~drop; drop |= both; boxdrop = np.zeros(len(F), bool)
for p, ch in REC:                                               # 직육면체 면: 그 면 자리의 원래 면(둥글게 뭉친 모서리 · 틀어져 앞뒤로 나온 살)을 뺌. 등 돌린 면과 옆면은 남김
    B = ch.get("box")
    if B is None or not B.any(): continue
    e1, e2 = vt.plane_axes(p); off = FC @ p["n"] - p["d"]; sel = np.nonzero((off > -0.08) & (off < 0.08) & (FN @ p["n"] > 0.3))[0]
    i, j = np.floor((FC[sel] @ e1 - ch["x0"]) / CELL).astype(int), np.floor((FC[sel] @ e2 - ch["y0"]) / CELL).astype(int); ok = (i >= 0) & (i < ch["nx"]) & (j >= 0) & (j < ch["ny"])
    boxdrop[sel[ok][B[j[ok], i[ok]]]] = True
boxdrop &= ~drop; drop |= boxdrop; np.save(os.path.join(out, "visual_drop.npy"), drop)
ok = [s for s in STAT if s["ok"]]; no = [s for s in STAT if not s["ok"]]
summ = dict(dry=DRY, box=BOX, box_faces=sum(b["ok"] for b in BOXES), box_faces_blocked=sum(not b["ok"] for b in BOXES), box_area_m2=round(sum(b["width"] * b["height"] for b in BOXES if b["ok"]), 2), box_faces_removed=int(boxdrop.sum()), blocks=len(STAT), blocks_ok=len(ok), length_ok_m=round(len(ok) * BLOCK * CELL, 1), length_blocked_m=round(len(no) * BLOCK * CELL, 1), cells_ok=int(sum(s["cells"] for s in ok)),
            blocked_by_depth=sum(s["prot"] > 0.15 for s in no), blocked_by_parallax=sum(s["parallax"] > 0.4 for s in no), blocked_by_color_and_parallax=sum(s["color"] > 0.12 and 0.2 < s["parallax"] <= 0.4 for s in no),
            color_median=round(float(np.median([s["color"] for s in STAT])), 3) if STAT else None, fillet_faces_removed=int(extra.sum()), occl=OCCL, occluded_view_cells=OCC["cells"], photo_frac=round(float(np.average([x["photo_frac"] for x in res["sheets"]], weights=[x["area"] for x in res["sheets"]])), 4), photo_frac_min=round(min(x["photo_frac"] for x in res["sheets"] if x["views"]), 3), seconds=round(time.time() - t0, 1), sheet_area_m2=res.get("sheet_area_m2"))
json.dump(dict(summary=summ, boxes=BOXES, blocks=STAT), open(os.path.join(out, "corners.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); print(json.dumps(summ, ensure_ascii=False))
