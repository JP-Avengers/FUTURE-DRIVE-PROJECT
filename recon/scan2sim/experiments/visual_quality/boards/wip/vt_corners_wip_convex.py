"""면과 면이 만나는 모서리: 두 판을 만나는 선까지 늘려 곧은 모서리로 (조건이 맞는 구간만). vt.py 는 그대로 두고 감싸서 씀.
조건: 판 끝에서 선까지 틈 ≤ 14 cm · 상대 면도 그 자리에 스캔 면이 있음 · 틈에 튀어나온 것이 없음(깊이) · 색이 주변과 다르면서 다른 자리 사진과 위치가 안 맞는 것이 없음.
python vt_corners.py <작업> <출력> [--dry]      # --dry: 재기만 (판은 그대로)"""
import sys, os, json, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
import numpy as np, vtc, vt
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
# 가려진 사진 걸러내기 (--occl): 카메라에서 칸까지 가는 길이 메쉬에 10 cm 넘게 앞에서 막히면 그 사진은 그 칸(과 둘레 2칸)에 쓰지 않음.
# 깊이 그림(256×192)만으로는 책장 같은 것에 가려진 것을 놓쳐, 가린 물체 너머의 밝은 벽 색이 칠해지는 일이 있었음 (책장 옆 흰 띠).
from scipy import ndimage as ndi
OCCL, RAD, OCC = "--occl" in sys.argv, 2, dict(cells=0, views=0)
SC = vtc.Scene(vtc.base_parts(G, ("Visual",))) if OCCL else None
o_vp = vt.view_pass
def view_pass(p, ch, cam, vids, depth_cache, **kw):
    out, thr, seen, agree = o_vp(p, ch, cam, vids, depth_cache, **kw)
    if not OCCL: return out, thr, seen, agree
    X = vt.cell_points(p, ch).reshape(-1, 3).astype(np.float32); ny, nx = ch["sup"].shape; res = []
    for k, idx, q, st in out:
        c0 = cam["T"][k][:3, 3].astype(np.float32); d = X[idx] - c0; dist = np.linalg.norm(d, axis=1); t, _, _ = SC.cast(c0, (d / dist[:, None]).astype(np.float32)); occ = t < dist - 0.10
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
    cc = np.zeros(base.shape, bool); S = np.full(base.shape, np.inf, np.float32); AX = np.zeros(base.shape, np.int8); CX = np.zeros(base.shape, bool)
    for q in ch["_planes"]:
        if q is p or abs(float(q["n"] @ p["n"])) > 0.3: continue
        if p["kind"] != "wall" or q["kind"] != "wall": continue                                                      # 벽 ↔ 벽 모서리만. 바닥 · 천장과 만나는 곳은 색이 달라(흰 벽 ↔ 바닥) 늘린 칸에 엉뚱한 색이 묻는 것을 확인함 → 제외
        t = qtree(q)
        if t is None: continue
        s = (X @ q["n"] - q["d"]).astype(np.float32); ax = 1 if abs(q["n"] @ e1) > abs(q["n"] @ e2) else 0            # ax = 선에 수직인 격자 축
        for cx in (False, True):                                                                                     # False = 안쪽 모서리(벽 ↔ 벽) · True = 바깥 모서리(기둥 · 장의 튀어나온 모서리)
            if cx: gap = (s <= 0.03) & (s >= -GAP) & ~sheet0 & ~ch["front"]; near = sheet0 & (s < -GAP) & (s >= -GAP - 0.10)
            else:  gap = (s >= -0.03) & (s <= GAP) & ~sheet0 & ~ch["front"]; near = sheet0 & (s > GAP) & (s <= GAP + 0.10)
            cand = gap & near.any(axis=ax, keepdims=True)
            if not cand.any(): continue
            jj, ii = np.nonzero(cand); Xq = X[jj, ii] - s[jj, ii][:, None] * q["n"] + (-0.10 if cx else 0.10) * p["n"]       # 상대 면 위의 점: 안쪽 모서리면 우리 면 앞, 바깥 모서리면 우리 면 뒤
            dq, _ = t.query(Xq, distance_upper_bound=0.08); ok = np.isfinite(dq)
            cc[jj[ok], ii[ok]] = True; S[jj[ok], ii[ok]] = np.minimum(S[jj[ok], ii[ok]], np.abs(s[jj[ok], ii[ok]])); AX[jj[ok], ii[ok]] = ax; CX[jj[ok], ii[ok]] = cx
    ch["cornerc"], ch["corner_s"], ch["corner_ax"], ch["corner_cx"] = cc, S, AX, CX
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
                STAT.append(dict(convex=bool(ch["corner_cx"][sl][cells].mean() > 0.5), kind=p["kind"], n=np.round(p["n"], 1).tolist(), cells=n, prot=round(prot, 2), hole=round(hole, 2), color=round(col, 3), parallax=round(pf, 2), views=npar, ok=bool(ok)))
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
    k = pid.setdefault(id(p), len(pid)); e1, e2 = vt.plane_axes(p); off = FC @ p["n"] - p["d"]; sel = np.nonzero((off > -0.08) & (off < 0.08))[0]
    i, j = np.floor((FC[sel] @ e1 - ch["x0"]) / CELL).astype(int), np.floor((FC[sel] @ e2 - ch["y0"]) / CELL).astype(int); ok = (i >= 0) & (i < ch["nx"]) & (j >= 0) & (j < ch["ny"])
    cxm = ch["corner_cx"][j[ok], i[ok]]; o_ = off[sel[ok]]
    f = sel[ok][cor[j[ok], i[ok]] & np.where(cxm, o_ < 0.03, o_ > -0.03)]; a = first[f]                               # 안쪽 모서리는 면 앞의 둥근 살, 바깥 모서리는 면 뒤의 둥근 살; both[f[(a != -1) & (a != k)]] = True; first[f[a == -1]] = k
extra = both & ~drop; drop |= both; np.save(os.path.join(out, "visual_drop.npy"), drop)
ok = [s for s in STAT if s["ok"]]; no = [s for s in STAT if not s["ok"]]
summ = dict(dry=DRY, convex_ok_m=round(sum(1 for x in STAT if x["ok"] and x["convex"]) * BLOCK * CELL, 1), convex_blocked_m=round(sum(1 for x in STAT if not x["ok"] and x["convex"]) * BLOCK * CELL, 1), blocks=len(STAT), blocks_ok=len(ok), length_ok_m=round(len(ok) * BLOCK * CELL, 1), length_blocked_m=round(len(no) * BLOCK * CELL, 1), cells_ok=int(sum(s["cells"] for s in ok)),
            blocked_by_depth=sum(s["prot"] > 0.15 for s in no), blocked_by_parallax=sum(s["parallax"] > 0.4 for s in no), blocked_by_color_and_parallax=sum(s["color"] > 0.12 and 0.2 < s["parallax"] <= 0.4 for s in no),
            color_median=round(float(np.median([s["color"] for s in STAT])), 3) if STAT else None, fillet_faces_removed=int(extra.sum()), occl=OCCL, occluded_view_cells=OCC["cells"], photo_frac=round(float(np.average([x["photo_frac"] for x in res["sheets"]], weights=[x["area"] for x in res["sheets"]])), 4), photo_frac_min=round(min(x["photo_frac"] for x in res["sheets"] if x["views"]), 3), seconds=round(time.time() - t0, 1), sheet_area_m2=res.get("sheet_area_m2"))
json.dump(dict(summary=summ, blocks=STAT), open(os.path.join(out, "corners.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); print(json.dumps(summ, ensure_ascii=False))
