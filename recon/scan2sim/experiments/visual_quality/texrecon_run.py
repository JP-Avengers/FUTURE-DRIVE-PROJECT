"""texrecon(mvs-texturing, Waechter 2014)으로 방 전체를 다시 칠함 — 면마다 선명 · 정면 · 안 가려진 사진 한 장을 골라 넓은 조각으로 붙이고, 조각 사이 밝기 차이를 방 전체에서 맞춤(이음매 맞춤).
지금 기본(①)은 노출이 제각각인 사진 수백 장의 색을 정점마다 평균 → 얼룩. 이것은 '고르기 + 맞추기'.

1) python texrecon_run.py prep <작업> <vt 출력(바탕)> <폴더> [--every=3] [--edge=0.05]
   <폴더>/mesh.ply (원래 메쉬 중 판에 안 덮인 면 + 판을 잘게 나눈 면), <폴더>/views/kf_XXXX.jpg + .cam (키프레임 every 장마다 가장 선명한 한 장, 사람 찍힌 것 뺌), <폴더>/src.npz
2) WSL: texrecon <폴더>/views <폴더>/mesh.ply <폴더>/out/tx --outlier_removal=gauss_clamping
3) python texrecon_run.py load <작업> <vt 출력(바탕)> <폴더> <새 vt 출력>
   texrecon 조각을 sheet_tx_*.npz/.jpg 로(cmpv · export_glb · novel_views 가 판처럼 그대로 읽음). 사진 한 장에 다 안 보여 texrecon 이 버린 면은 바탕 그대로(원래 메쉬 정점 색 · 판 텍스쳐).
배경막 · 바닥 메움 · 다시 만든 의자(extra)는 바탕 그대로."""
import sys, os, glob, json, shutil
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "leg_votes"))
import numpy as np, cv2, vtc, views

def refine(v, f, uv, L, it=14):
    """면마다 가장 긴 모서리(> L)만 가운데에서 나눔(Rivara 식 — 긴 모서리를 다 나누면 가는 삼각형이 잘게 쪼개져 면이 28 배로 늘었다). 이웃 면도 같은 가운데 점을 써서 T 자 틈이 없음. 평면 판이라 모양은 그대로, uv 도 선형이라 가운데 값 그대로."""
    v, uv, f = v.astype(np.float64), uv.astype(np.float64), f.astype(np.int64)
    for _ in range(it * 3):
        a, b = f, np.roll(f, -1, 1)                                                     # 모서리 k: 꼭짓점 k → k+1
        ln = np.linalg.norm(v[a] - v[b], axis=2); i = np.argmax(ln, 1); big = ln[np.arange(len(f)), i] > L
        if not big.any(): break
        N = len(v); key = np.minimum(a, b) * N + np.maximum(a, b); lg = np.isin(key, key[np.nonzero(big)[0], i[big]]); uk, inv = np.unique(key[lg], return_inverse=True)
        p, q = uk // N, uk % N; v = np.vstack([v, (v[p] + v[q]) / 2]); uv = np.vstack([uv, (uv[p] + uv[q]) / 2])
        mid = np.full(f.shape, -1); mid[lg] = N + inv; cnt = lg.sum(1); out = [f[cnt == 0]]
        for c in (1, 2, 3):
            s = np.nonzero(cnt == c)[0]
            if not len(s): continue
            ff, mm, gg = f[s], mid[s], lg[s]
            if c == 1: r = np.argmax(gg, 1)                                             # 나뉜 모서리를 0 번(0→1)으로
            elif c == 2: r = (np.argmin(gg, 1) + 1) % 3                                 # 안 나뉜 모서리를 2 번(2→0)으로
            else: r = np.zeros(len(s), int)
            ix = (r[:, None] + np.arange(3)) % 3; ff = np.take_along_axis(ff, ix, 1); mm = np.take_along_axis(mm, ix, 1)
            v0, v1, v2, m01, m12, m20 = ff[:, 0], ff[:, 1], ff[:, 2], mm[:, 0], mm[:, 1], mm[:, 2]
            if c == 1: out += [np.c_[v0, m01, v2], np.c_[m01, v1, v2]]
            elif c == 2: out += [np.c_[m01, v1, m12], np.c_[v0, m01, m12], np.c_[v0, m12, v2]]
            else: out += [np.c_[v0, m01, m20], np.c_[m01, v1, m12], np.c_[m20, m12, v2], np.c_[m01, m12, m20]]
        f = np.vstack(out)
    return v, f, uv

def regrid(v, f, uv, L):
    """판을 고른 삼각형으로 새로 짬: 판의 겉모양(삼각형 합집합을 R=5 mm 격자에 그림)의 윤곽 점(L/3 간격) + 안쪽 L 격자 → Delaunay → 가운데가 겉모양 안인 삼각형만.
    (원래 판은 몇 m 짜리 가는 삼각형 · 서로 겹친 띠로 되어 있어 — 판 012 는 33 m² 에 짜임새 테두리 4 km — 모서리를 나누는 방식으로는 판 200 m² 가 면 450 ~ 710 만 개가 됐다.)
    겉모양을 5 mm 격자로 따므로 테두리가 몇 mm 달라질 수 있음. uv 는 평면 좌표의 1 차식이라 그대로 옮김."""
    from scipy.spatial import Delaunay
    v = v.astype(np.float64); c = v.mean(0); _, _, Vt = np.linalg.svd(v - c, full_matrices=False); e = Vt[:2]
    p = (v - c) @ e.T; A = np.linalg.lstsq(np.c_[p, np.ones(len(p))], uv.astype(np.float64), rcond=None)[0]
    R = 0.005; lo = p.min(0) - 3 * R; sz = np.ceil((p.max(0) - lo) / R).astype(int) + 4; m = np.zeros((sz[1], sz[0]), np.uint8)
    for t in np.round((p[f] - lo) / R * 16 - 8).astype(np.int32): cv2.fillConvexPoly(m, t, 1, lineType=cv2.LINE_8, shift=4)     # 화소 (i, j) 의 가운데 = lo + (j + .5, i + .5) R
    to = lambda xy: lo + (np.asarray(xy, np.float64) + 0.5) * R
    cs, _ = cv2.findContours(m, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE); bp = []
    for cc in cs:
        q = cv2.approxPolyDP(cc, 0.8, True)[:, 0].astype(np.float64)
        if len(q) < 3: q = cc[:, 0].astype(np.float64)
        q2 = np.vstack([q, q[:1]]); seg = np.linalg.norm(np.diff(q2, axis=0), axis=1); s = np.r_[0, np.cumsum(seg)]
        if s[-1] <= 0: continue
        k = max(3, int(np.ceil(s[-1] * R / (L / 3)))); tt = np.linspace(0, s[-1], k, endpoint=False)
        bp.append(np.c_[np.interp(tt, s, q2[:, 0]), np.interp(tt, s, q2[:, 1])])
    dt = cv2.distanceTransform(m, cv2.DIST_L2, 5) * R
    gx, gy = np.meshgrid(np.arange(L / 2, sz[0] * R, L) / R - 0.5, np.arange(L / 2, sz[1] * R, L) / R - 0.5); g = np.c_[gx.ravel(), gy.ravel()]
    g = g[dt[np.clip(np.round(g[:, 1]).astype(int), 0, sz[1] - 1), np.clip(np.round(g[:, 0]).astype(int), 0, sz[0] - 1)] > 0.6 * L]   # 윤곽에 너무 붙은 격자점은 빼서 가는 삼각형을 막음
    P = to(np.vstack(bp + [g])); tri = Delaunay(P).simplices; cxy = (P[tri].mean(1) - lo) / R - 0.5
    keep = m[np.clip(np.round(cxy[:, 1]).astype(int), 0, sz[1] - 1), np.clip(np.round(cxy[:, 0]).astype(int), 0, sz[0] - 1)] > 0; tri = tri[keep]
    nf = np.cross(np.c_[P[tri[:, 1]] - P[tri[:, 0]], np.zeros(len(tri))], np.c_[P[tri[:, 2]] - P[tri[:, 0]], np.zeros(len(tri))])[:, 2]
    o = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]).sum(0) @ np.cross(e[0], e[1])     # 원래 면의 앞쪽(법선)과 같게
    tri = np.where(((nf > 0) == (o > 0))[:, None], tri, tri[:, ::-1])
    used = np.unique(tri); rm = np.full(len(P), -1); rm[used] = np.arange(len(used)); P = P[used]; tri = rm[tri]
    a0 = m.sum() * R * R; a1 = np.abs(np.cross(P[tri[:, 1]] - P[tri[:, 0]], P[tri[:, 2]] - P[tri[:, 0]])).sum() / 2
    return c + P @ e, tri, np.c_[P, np.ones(len(P))] @ A, a1 / max(a0, 1e-9)

def write_ply(path, v, f):
    with open(path, "wb") as fp:
        fp.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(v)}\nproperty float x\nproperty float y\nproperty float z\nelement face {len(f)}\nproperty list uchar int vertex_indices\nend_header\n".encode())
        fp.write(np.asarray(v, "<f4").tobytes()); rec = np.zeros(len(f), [("n", "u1"), ("i", "<i4", 3)]); rec["n"] = 3; rec["i"] = f; fp.write(rec.tobytes())

def base(job, out):
    G = vtc.read_prims(vtc.usd_path(job)); V, F, _ = G["Visual"]
    if os.path.exists(os.path.join(out, "visual_points.npy")): V = np.load(os.path.join(out, "visual_points.npy"))
    return V, F, np.load(os.path.join(out, "visual_drop.npy"))

def cmd_prep(job, out, d):
    EV = int(next((a[8:] for a in sys.argv if a.startswith("--every=")), 3)); L = float(next((a[7:] for a in sys.argv if a.startswith("--edge=")), 0.05))
    os.makedirs(os.path.join(d, "views"), exist_ok=True); V, F, drop = base(job, out); keep = np.nonzero(~drop)[0]
    used = np.unique(F[keep]); rm = np.full(len(V), -1); rm[used] = np.arange(len(used)); Vs, Fs = [V[used]], [rm[F[keep]]]; nv = len(used)
    src = dict(vis_face=keep, sheet_names=[], sheet_nf=[]); sv, sf, su = [], [], []
    for p in sorted(glob.glob(os.path.join(out, "sheet_*.npz"))):
        s = np.load(p)
        if len(s["f"]) == 0: continue
        v0 = s["v"].astype(np.float64); sg = np.linalg.svd(v0 - v0.mean(0), compute_uv=False); nf_ = np.cross(v0[s["f"][:, 1]] - v0[s["f"][:, 0]], v0[s["f"][:, 2]] - v0[s["f"][:, 0]])
        sd = nf_ @ np.linalg.svd(v0 - v0.mean(0), full_matrices=False)[2][2]; flat = sg[2] / np.sqrt(len(v0)) < 0.003 and min((sd > 0).mean(), (sd < 0).mean()) < 0.02
        if flat: v, f, uv, cov = regrid(s["v"], s["f"], s["uv"], L)                     # 평평하고 한쪽만 보는 판 → 고른 격자로 새로
        else: v, f, uv = refine(s["v"], s["f"], s["uv"], L); cov = 1.0; print("평평한 판 아님 → 원래 짜임새 나눔", os.path.basename(p), len(s["f"]), "→", len(f), flush=True)   # 상자 · 앞뒤 겹친 판
        Vs.append(v); Fs.append(f + nv); nv += len(v)
        if abs(cov - 1) > 0.01: print("넓이 차이", os.path.basename(p), round(cov, 4), flush=True)
        src["sheet_names"].append(os.path.basename(p)[:-4]); src["sheet_nf"].append(len(f)); sv.append(v); sf.append(f); su.append(uv)
    Vm, Fm = np.vstack(Vs), np.vstack(Fs); write_ply(os.path.join(d, "mesh.ply"), Vm, Fm)
    np.savez(os.path.join(d, "src.npz"), vis_face=keep, sheet_names=np.array(src["sheet_names"]), sheet_nf=np.array(src["sheet_nf"]), **{f"sv{i}": x for i, x in enumerate(sv)}, **{f"sf{i}": x for i, x in enumerate(sf)}, **{f"su{i}": x for i, x in enumerate(su)})
    print(json.dumps(dict(faces=len(Fm), visual_faces=len(keep), sheet_faces=int(sum(src["sheet_nf"])), sheets=len(sv))), flush=True)
    if "--mesh-only" in sys.argv: return                                                # 사진은 이미 있음 — 메쉬만 다시
    cam = vtc.cameras(job); rows = np.asarray(cam["row"]).astype(int); T = cam["T"]; KW = cam["K"]; FX, FY, CX, CY = np.array(KW[2:]) * (1920.0 / KW[0]); N = len(rows)
    yp = os.path.join(job, "yolo_masks.npz"); person = set()
    if os.path.exists(yp):
        y = np.load(yp); pm = np.unpackbits(y["person"], axis=-1); person = {int(j) for j, m in zip(y["j"], pm) if m.any()}
    groups = [[j for j in range(g, min(g + EV, N)) if j not in person] for g in range(0, N, EV)]; groups = [g for g in groups if g]; nw = 0; sharp = []
    for c0 in range(0, len(groups), 40):
        gs = groups[c0:c0 + 40]; js = [j for g in gs for j in g]; fr = vtc.read_frames_exact(cam["video"], [rows[j] + views.VSHIFT for j in js])
        for g in gs:
            sc = []
            for j in g:
                im = fr.get(int(rows[j]) + views.VSHIFT)
                if im is None: continue
                gy = cv2.cvtColor(cv2.resize(im, (480, 360), interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2GRAY); sc.append((cv2.Laplacian(gy, cv2.CV_32F).var(), j))
            if not sc: continue
            s, j = max(sc); sharp.append(s); R = T[j][:3, :3]; c = T[j][:3, 3]; Rw = R.T; t = -Rw @ c; nm = os.path.join(d, "views", f"kf_{j:04d}")
            cv2.imwrite(nm + ".jpg", fr[int(rows[j]) + views.VSHIFT][:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])
            with open(nm + ".cam", "w") as fp:
                fp.write(" ".join(f"{x:.9g}" for x in np.r_[t, Rw.ravel()]) + "\n"); fp.write(f"{FX / 1920.0:.9g} 0 0 {FY / FX:.9g} {CX / 1920.0:.9g} {CY / 1440.0:.9g}\n")
            nw += 1
        print("사진", nw, "/", len(groups), flush=True)
    print(json.dumps(dict(views=nw, skipped_person=len(person), sharp_median=round(float(np.median(sharp)), 1))))

def cmd_norm(job, out, d):
    """사진마다 노출 · 색 배율을 맞춤: 같은 자세에서 바탕(①, 수백 장 평균이라 밝기가 고름)을 그린 그림과 견줘, 선형 빛의 비(채널마다)의 중앙값으로 나눔 → <폴더>/views_n.
    (texrecon 첫 결과: 가구는 선명해졌으나 흰 벽에 경계가 또렷한 회색 조각 — 조각마다 고른 사진의 자동 노출이 0.5 ~ 1.7 배로 달라 이음매 맞춤으로 다 못 메움.)"""
    import cmpv
    _, _, sc = cmpv.scenes(job, out); vd, nd = os.path.join(d, "views"), os.path.join(d, "views_n"); os.makedirs(nd, exist_ok=True); gains = []
    for p in sorted(glob.glob(os.path.join(vd, "*.cam"))):
        l = open(p).read().split(); t = np.array(l[:3], float); Rw = np.array(l[3:12], float).reshape(3, 3); fl, pa, ppx, ppy = float(l[12]), float(l[15]), float(l[16]), float(l[17])
        T = np.eye(4); T[:3, :3] = Rw.T; T[:3, 3] = -Rw.T @ t; W, H = 320, 240; K = (1920, 1440, fl * 1920, fl * 1920 * pa, ppx * 1920, ppy * 1440)
        im, hit, _ = sc.view(T, K, (W, H)); ph = cv2.imread(p[:-4] + ".jpg")[:, :, ::-1]; sm = cv2.resize(ph, (W, H), interpolation=cv2.INTER_AREA)
        a, b = vtc.srgb2lin(sm.astype(np.float32) / 255), vtc.srgb2lin(np.clip(im.astype(np.float32) / (255 if im.dtype == np.uint8 else 1), 0, 1))
        ok = hit & (a.max(-1) < 0.9) & (b.max(-1) < 0.9) & (a.min(-1) > 0.01) & (b.min(-1) > 0.01)
        g = np.exp(np.median(np.log(a[ok] / b[ok]), 0)) if ok.sum() > 2000 else np.ones(3)
        gains.append(np.clip(g, 0.4, 2.5))
    gains = np.array(gains); gm = np.median(gains, 0)                                     # 가운데 사진의 밝기에 맞춤(바탕은 사진보다 어두움 — 배율 중앙값 1.19)
    for p, g in zip(sorted(glob.glob(os.path.join(vd, "*.cam"))), gains):
        ph = cv2.imread(p[:-4] + ".jpg")[:, :, ::-1]; lin = vtc.srgb2lin(ph.astype(np.float32) / 255) / (g / gm)
        cv2.imwrite(os.path.join(nd, os.path.basename(p)[:-4] + ".jpg"), (np.clip(vtc.lin2srgb(np.clip(lin, 0, 1)), 0, 1) * 255 + 0.5).astype(np.uint8)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95]); shutil.copy(p, nd)
    np.save(os.path.join(nd, "gains.npy"), gains); print(json.dumps(dict(views=len(gains), gain_pct=np.percentile(gains.mean(1), [5, 50, 95]).round(3).tolist(), wb_spread=np.percentile(gains.max(1) / gains.min(1), [50, 95]).round(3).tolist())))

def read_obj(path):
    """texrecon OBJ → 재질마다 (꼭짓점 위치 (F,3,3), uv (F,3,2)), 텍스쳐 파일"""
    Vs, VTs, cur, faces, mtl = [], [], None, {}, {}
    for ln in open(path, encoding="utf-8", errors="ignore"):
        if ln.startswith("v "): Vs.append(ln.split()[1:4])
        elif ln.startswith("vt "): VTs.append(ln.split()[1:3])
        elif ln.startswith("usemtl "): cur = ln.split()[1]; faces.setdefault(cur, [])
        elif ln.startswith("f "): faces[cur].append([x.split("/")[:2] for x in ln.split()[1:4]])
    V = np.array(Vs, np.float64); VT = np.array(VTs, np.float64); d = os.path.dirname(path); name = None
    for ln in open(os.path.join(d, os.path.basename(path)[:-4] + ".mtl"), encoding="utf-8", errors="ignore"):
        if ln.startswith("newmtl "): name = ln.split()[1]
        elif ln.strip().startswith("map_Kd ") and name: mtl[name] = os.path.join(d, ln.split(None, 1)[1].strip())
    res = {}
    for m, fl in faces.items():
        a = np.array(fl, np.int64) - 1; res[m] = (V[a[:, :, 0]], VT[a[:, :, 1]], mtl.get(m))
    return res

def cmd_load(job, out, d, new):
    os.makedirs(new, exist_ok=True)
    for p in glob.glob(os.path.join(out, "*")):
        b = os.path.basename(p)
        if os.path.isfile(p) and not b.startswith("sheet_"): shutil.copy(p, new)
    for p in glob.glob(os.path.join(new, "sheet_*")): os.remove(p)
    from scipy.spatial import cKDTree
    V, F, drop = base(job, out); s = np.load(os.path.join(d, "src.npz")); keep = s["vis_face"]; KS = "--keep-sheets" in sys.argv     # --keep-sheets: 판(벽 · 천장 · 바닥)은 바탕 그대로, texrecon 은 나머지 메쉬(가구 등)에만
    if KS:
        Q = V[F[keep]].astype(np.float64); qc = Q.mean(1); qn = np.cross(Q[:, 1] - Q[:, 0], Q[:, 2] - Q[:, 0]); qn /= np.linalg.norm(qn, axis=1, keepdims=True) + 1e-12; wall = np.zeros(len(qc), bool)
        PD = float(next((x[13:] for x in sys.argv if x.startswith("--plane-dist=")), 0.06))      # 벽 · 천장 · 바닥 평면 바로 옆(PD 안, 같은 쪽을 봄)의 메쉬 면은 바탕 색 그대로 — T2 에서 책장 위 벽 띠 · 화이트보드 아래 · 조명 둘레에 회색 조각이 남았다
        for nm in s["sheet_names"]:
            z = np.load(os.path.join(out, f"{nm}.npz")); v0 = z["v"].astype(np.float64)
            if len(v0) < 3: continue
            c0 = v0.mean(0); _, sg, Vt = np.linalg.svd(v0 - c0, full_matrices=False)
            if sg[2] / np.sqrt(len(v0)) > 0.003 or sg[1] / np.sqrt(len(v0)) < 0.2: continue   # 평평하고 넓은 판만(벽 · 천장 · 바닥 · 화이트보드)
            n0 = Vt[2]; wall |= (np.abs((qc - c0) @ n0) < PD) & (np.abs(qn @ n0) > 0.85)
        kv = cKDTree(qc[~wall]); print("평면 옆이라 바탕 색으로 둔 메쉬 면", int(wall.sum()), "/", len(wall), flush=True)
    obj = read_obj(os.path.join(d, next((x[6:] for x in sys.argv if x.startswith("--out=")), "out"), "tx.obj")); cen = []; k = 0; ntx = 0     # --out=out_n: 노출 맞춘 사진(norm)으로 돌린 결과
    for m, (P, UV, tex) in obj.items():
        if tex is None or not len(P): continue
        if KS:
            iv = kv.query(P.mean(1), distance_upper_bound=2e-4)[0] < 2e-4; P, UV = P[iv], UV[iv]
            if not len(P): continue
        cen.append(P.mean(1)); im = cv2.imread(tex); cv2.imwrite(os.path.join(new, f"sheet_tx_{k:03d}.jpg"), im, [cv2.IMWRITE_JPEG_QUALITY, 94])
        np.savez(os.path.join(new, f"sheet_tx_{k:03d}.npz"), v=P.reshape(-1, 3).astype(np.float32), f=np.arange(len(P) * 3).reshape(-1, 3), uv=UV.reshape(-1, 2).astype(np.float32)); k += 1; ntx += len(P)
    kd = cKDTree(np.vstack(cen)); seen = lambda P: kd.query(P.mean(1), distance_upper_bound=2e-4)[0] < 2e-4      # 면 가운데가 0.2 mm 안에 있으면 칠한 면(OBJ 는 소수 자리를 줄여 씀)
    vk = seen(V[F[keep]].astype(np.float64)); nd = drop.copy(); nd[keep[vk]] = True; np.save(os.path.join(new, "visual_drop.npy"), nd)   # 칠한 면은 원래 메쉬에서 지움, 못 칠한 면은 남김
    ns = 0
    for i, nm in enumerate(s["sheet_names"]):
        if KS: shutil.copy(os.path.join(out, f"{nm}.npz"), new); shutil.copy(os.path.join(out, f"{nm}.jpg"), new); continue
        v, f, uv = s[f"sv{i}"], s[f"sf{i}"], s[f"su{i}"]; un = ~seen(v[f])
        if un.any(): np.savez(os.path.join(new, f"{nm}.npz"), v=v.astype(np.float32), f=f[un], uv=uv.astype(np.float32)); shutil.copy(os.path.join(out, f"{nm}.jpg"), os.path.join(new, f"{nm}.jpg")); ns += int(un.sum())
    r = json.load(open(os.path.join(new, "result.json"), encoding="utf-8")) if os.path.exists(os.path.join(new, "result.json")) else {}
    r["texrecon"] = dict(atlases=k, textured_faces=ntx, visual_left=int((~vk).sum()), sheet_left=ns); json.dump(r, open(os.path.join(new, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(json.dumps(r["texrecon"]))

if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    {"prep": lambda: cmd_prep(*a[1:4]), "norm": lambda: cmd_norm(*a[1:4]), "load": lambda: cmd_load(*a[1:5])}[a[0]]()
