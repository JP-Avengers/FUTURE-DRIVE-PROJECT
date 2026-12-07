"""바닥에 놓인 작은 직육면체(본체 · 상자 · 낮은 장)를 곧은 상자 + 사진 텍스쳐로 바꿈.
python vt_boxes.py <작업> <vt 출력(바탕)> <새 출력> [--dry]
찾는 법: 위를 보는 평평한 면(윗면)이 네모이고, 그 변 아래로 바닥까지 서 있는 옆면이 두 개 넘게 보이면 상자.
 (의자 앉는 면 · 책상처럼 아래가 빈 것은 옆면이 없어 빠짐. 한 구간만 합쳐도 면이 더 평평해지지 않아 — one_segment/RESULT.md — 지금 메쉬에서 그대로 찾음)
입히는 법: 면마다 그 면을 정면 · 가까이 · 덜 흔들리게 본 사진을 고르고, 사진의 깊이가 면과 3 cm 안으로 맞는 화소만 씀(앞을 가린 것 · 어긋난 것 제외).
지키는 것: 윗면과 옆면 하나 이상에 사진이 절반 넘게 덮여야 함(덜 덮인 면은 상자의 가운데 색으로 칠함).
  상자로 바꾼 뒤 둘레의 깊이 점이 면에서 크게 멀어지면(평균 거리 1.25배 넘음) 그 상자는 되돌림 — 원래 메쉬는 같은 깊이로 만든 것이라 맞는 상자도 1.0 ~ 1.15배쯤 나오고, 면 하나가 5 cm 틀리면 2배쯤 나옴."""
import sys, os, json, math, shutil, time, csv, glob
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, open3d as o3d, vtc, vt
from scipy import ndimage as ndi
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DRY = "--dry" in sys.argv; t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); ZF = float(np.median(G["FloorFill"][0][:, 2])) if "FloorFill" in G else 0.0
g, HMIN, HMAX, SMIN, SMAX, FILL, SIDE, TS, AGREE, MARG, GUARD = 0.02, 0.15, 1.0, 0.12, 0.90, 0.60, 0.40, 0.004, 0.03, 0.04, 1.25      # 격자 · 상자 높이 · 변 길이 · 네모 안이 찬 비율 · 옆면이 보인 비율 · 텍셀 · 깊이 맞음 · 지우는 여유

# 1) 위를 보는 면을 위에서 내려다본 격자로: 칸마다 높이 → 높이가 이어지는(1.5 cm 안) 덩어리 = 윗면 후보
up = ~drop & (n[:, 2] > 0.85) & (c[:, 2] > ZF + HMIN) & (c[:, 2] < ZF + HMAX); o = c[up, :2].min(0) - g; ij = ((c[up, :2] - o) / g).astype(int); nx, ny = ij.max(0) + 2
wsum = np.zeros((nx, ny)); zsum = np.zeros((nx, ny)); np.add.at(wsum, (ij[:, 0], ij[:, 1]), ar[up]); np.add.at(zsum, (ij[:, 0], ij[:, 1]), ar[up] * c[up, 2]); has = wsum > g * g * 0.3; hgt = np.where(has, zsum / np.maximum(wsum, 1e-12), np.nan)
lab = np.zeros((nx, ny), int); k = 0
for zl in np.arange(ZF + HMIN, ZF + HMAX, 0.01):                 # 높이 띠(3 cm, 1 cm 씩 옮김)마다 이어진 덩어리 — 가장 크게 잡힌 것을 씀
    l, m = ndi.label(has & (np.abs(hgt - zl) < 0.015))
    for q in range(1, m + 1):
        mk = l == q
        if mk.sum() * g * g < SMIN * SMIN: continue
        old = np.unique(lab[mk]); old = old[old > 0]
        if any((lab == o_).sum() >= mk.sum() for o_ in old): continue
        for o_ in old: lab[lab == o_] = 0
        k += 1; lab[mk] = k
side_ok = ~drop & (np.abs(n[:, 2]) < 0.35); boxes, skipped = [], []
for q in np.unique(lab[lab > 0]):
    mk = ndi.binary_closing(lab == q, iterations=1); pts = np.argwhere(mk).astype(np.float32); (cx_, cy_), (w_, l_), th = cv2.minAreaRect(pts); zt = float(np.nanmedian(hgt[lab == q])); cen = o + (np.array([cx_, cy_]) + .5) * g
    w_, l_ = (w_ + 1) * g, (l_ + 1) * g; info = dict(center=np.round(cen, 2).tolist(), top=round(zt - ZF, 2), size=[round(w_, 2), round(l_, 2)])
    if not (SMIN <= min(w_, l_) and max(w_, l_) <= SMAX): continue
    a = math.radians(th); ax = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]]); half = np.array([w_, l_]) / 2
    rel = c[:, :2] - cen; near = side_ok & (np.abs(rel @ ax[0]) < half[0] + 0.06) & (np.abs(rel @ ax[1]) < half[1] + 0.06) & (c[:, 2] > ZF + 0.05) & (c[:, 2] < zt)
    cells = o + (np.argwhere(lab == q) + .5) * g; yaws = [a]
    if ar[near].sum() > 0.02:                                    # 방향 후보 둘: 윗면을 가장 꽉 채우는 네모의 방향 · 옆면 법선에서 가장 흔한 방향(90도로 접음). 윗면을 덜 채우지 않으면 옆면 쪽을 씀(더 정확) — 벽 · 책상이 가까우면 옆면 쪽이 그쪽에 끌려가므로 채움으로 가림
        an = np.degrees(np.arctan2(n[near, 1], n[near, 0])) % 90; hist = np.bincount(an.astype(int) % 90, weights=ar[near], minlength=90); sm = np.convolve(np.r_[hist[-3:], hist, hist[:3]], np.ones(7), "same")[3:-3]; pk = int(np.argmax(sm))
        dlt = (an - pk + 45) % 90 - 45; sel = np.abs(dlt) < 6; yaws.append(math.radians(pk + float(np.average(dlt[sel], weights=ar[near][sel]))))
    best = None
    for yi, a_ in enumerate(yaws):
        ax_ = np.array([[math.cos(a_), math.sin(a_)], [-math.sin(a_), math.cos(a_)]]); pr = (cells - cen) @ ax_.T; lo, hi = pr.min(0) - g / 2, pr.max(0) + g / 2; fl = float(len(cells) * g * g / max(np.prod(hi - lo), 1e-9))
        if best is None or fl >= best[0] - 0.03: best = (fl, a_, ax_, lo, hi)
    fill, a, ax, lo, hi = best; cen = cen + ax.T @ ((lo + hi) / 2); half = (hi - lo) / 2; info["fill"] = round(fill, 2)
    if fill < FILL: info["why"] = "윗면이 네모가 아님"; skipped.append(info); continue
    sides = []
    for e, hh, other in [(ax[0], half[0], 1), (-ax[0], half[0], 1), (ax[1], half[1], 0), (-ax[1], half[1], 0)]:        # 변마다: 바깥을 보는 서 있는 면이 그 변 아래에 얼마나 있나
        dd = (c[:, :2] - cen) @ e; along = (c[:, :2] - cen) @ ax[other]; m = side_ok & (n[:, :2] @ e > 0.7) & (np.abs(dd - hh) < 0.06) & (np.abs(along) < half[other] + 0.03) & (c[:, 2] > ZF + 0.05) & (c[:, 2] < zt)
        cov = float(ar[m].sum() / max(2 * half[other] * (zt - ZF - 0.05), 1e-9)); sides.append(dict(cov=round(cov, 2), pos=float(np.average(dd[m], weights=ar[m])) if m.sum() > 20 else hh, seen=cov >= SIDE))
    info["sides_seen"] = [s_["cov"] for s_ in sides]
    if sum(s_["seen"] for s_ in sides) < 2: info["why"] = "옆면이 안 보임(아래가 빈 것)"; skipped.append(info); continue
    lo0, hi0 = (-sides[1]["pos"] if sides[1]["seen"] else -half[0]), (sides[0]["pos"] if sides[0]["seen"] else half[0]); lo1, hi1 = (-sides[3]["pos"] if sides[3]["seen"] else -half[1]), (sides[2]["pos"] if sides[2]["seen"] else half[1])   # 보인 옆면은 그 면의 자리로 (윗면은 가장자리가 둥글게 깎여 작게 잡힘)
    cen2 = cen + ax[0] * (lo0 + hi0) / 2 + ax[1] * (lo1 + hi1) / 2; info.update(center=np.round(cen2, 3).tolist(), size=[round(hi0 - lo0, 3), round(hi1 - lo1, 3)], yaw_deg=round(math.degrees(a) % 90, 1), ax=ax.tolist(), ztop=zt, seen=[bool(s_["seen"]) for s_ in sides]); boxes.append(info)
print(f"윗면 후보 {len(np.unique(lab[lab > 0]))} · 상자 {len(boxes)} · 버림 {len(skipped)} · {time.time() - t0:.0f}초", flush=True)
for b in boxes: print("  상자", {k_: v_ for k_, v_ in b.items() if k_ not in ("ax", "ztop")})
if DRY:
    for b in skipped: print("  버림", b)
    sys.exit()

# 2) 면마다 볼 사진 고르기 (깊이만으로): 상자 = 윗면 + 옆면 넷. 면 = (왼쪽 위 모서리 O, 오른쪽 U, 아래쪽 W, 폭, 높이, 바깥 법선)
cam = vtc.cameras(job); T = cam["T"]; N = len(T); w, h, fx, fy, cx, cy = cam["K"]; w, h = int(w), int(h); camC = T[:, :3, 3]; fwd = T[:, :3, 2]; KI = np.arange(N)
od = np.array([[float(x) for x in r[:13]] for r in list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]]); qd = od[:, 5:9]
ang = 2 * np.arccos(np.abs((qd[1:] * qd[:-1]).sum(1)).clip(0, 1)) / np.maximum(np.diff(od[:, 0]), 1e-4); lin = np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / np.maximum(np.diff(od[:, 0]), 1e-4); ang, lin = np.r_[ang, ang[-1]], np.r_[lin, lin[-1]]
sharp = (1.0 / (1.0 + (ang[cam["row"]] / 0.35) ** 2 + (lin[cam["row"]] / 1.2) ** 2)).clip(0.15, 1); Kf = od[cam["row"], 9:13]
people = np.zeros(N, bool)                                   # 사람(움직이는 것)이 찍힌 구간은 쓰지 않음: --people=처음-끝,처음-끝 (people_frames.py 가 찾아 줌)
for r_ in next((a_[9:] for a_ in sys.argv if a_.startswith("--people=")), "").split(","):
    if r_: people |= (KI >= int(r_.split("-")[0])) & (KI <= int(r_.split("-")[1]))
dcache = {}
def depth(k):
    if k not in dcache: dcache[k] = vtc.read_depth(cam["depth"][k])
    return dcache[k]
def faces_of(b):
    ax = np.array(b["ax"]); cen = np.array(b["center"]); hx, hy = np.array(b["size"]) / 2; zt = b["ztop"]; z = np.array([0, 0, 1.0]); a0, a1 = np.r_[ax[0], 0], np.r_[ax[1], 0]; C3 = np.r_[cen, zt]; fs = [("top", C3 - a0 * hx - a1 * hy, a0, a1, 2 * hx, 2 * hy, z, True)]
    for i, (e, hh, t_, ht) in enumerate([(a0, hx, a1, hy), (-a0, hx, a1, hy), (a1, hy, a0, hx), (-a1, hy, a0, hx)]):
        U = np.cross(z, e); fs.append((f"side{i}", C3 + e * hh - U * ht, U, -z, 2 * ht, zt - ZF, e, b["seen"][i]))
    return fs
def texel_points(O, U, W, wu, hv):
    tw, th_ = max(2, int(math.ceil(wu / TS))), max(2, int(math.ceil(hv / TS))); ii, jj = np.meshgrid((np.arange(tw) + .5) * wu / tw, (np.arange(th_) + .5) * hv / th_); return O + U * ii[..., None] + W * jj[..., None]
def agree_mask(X, k):
    """텍셀 3D 점이 키프레임 k 의 깊이와 맞는가 (가려짐 · 어긋남 제외) → (맞음, 카메라 좌표)"""
    Xc = (X - T[k][:3, 3]) @ T[k][:3, :3]; z = Xc[..., 2]; ok = z > 0.2; zz = np.where(ok, z, 1.0); u = np.round(Xc[..., 0] / zz * fx + cx).astype(int); v = np.round(Xc[..., 1] / zz * fy + cy).astype(int); ok &= (u >= 1) & (u < w - 1) & (v >= 1) & (v < h - 1)
    D = depth(k); dm = D[v.clip(0, h - 1), u.clip(0, w - 1)]; return ok & (dm > 0.2) & (np.abs(dm - z) < AGREE), Xc
plan = []
for bi, b in enumerate(boxes):
    for name, O, U, W, wu, hv, Nf, seen in faces_of(b):
        X = texel_points(O, U, W, wu, hv); ctr = O + U * wu / 2 + W * hv / 2; dv = ctr - camC; dist = np.linalg.norm(dv, axis=1); look = (dv * fwd).sum(1) / dist; front = -(dv @ Nf) / dist
        sc = np.where((dist > 0.45) & (dist < 3.0) & (look > 0.8) & (front > 0.3) & ~people, front * sharp / (0.5 + dist), 0); cands = []
        for k in np.argsort(-sc)[:40]:
            if sc[k] <= 0: break
            if any(abs(int(k) - k2) < 8 for _, k2 in cands): continue
            cov = float(agree_mask(X[::4, ::4], int(k))[0].mean())
            if cov > 0.25: cands.append((cov * sc[k], int(k)))
            if len(cands) >= 8: break
        plan.append(dict(box=bi, name=name, O=O, U=U, W=W, wu=wu, hv=hv, N=Nf, X=X, views=[k for _, k in sorted(cands, reverse=True)[:4]]))
need = sorted({k for p in plan for k in p["views"]}); fr = vt.read_frames(cam["video"], [cam["row"][k] for k in need]); photos = {k: fr[int(cam["row"][k])] for k in need if int(cam["row"][k]) in fr}
print(f"면 {len(plan)} · 읽은 사진 {len(photos)} · {time.time() - t0:.0f}초", flush=True)

# 3) 굽기: 가장 좋은 사진부터 깊이가 맞는 화소를 채움. 둘째 사진부터는 겹친 곳에서 밝기를 맞춰 빈 곳만 채움. 남은 곳은 둘레 색으로 메움.
for p in plan:
    X = p["X"]; th_, tw = X.shape[:2]; tex = np.zeros((th_, tw, 3), np.float32); got = np.zeros((th_, tw), bool); used = []
    for k in p["views"]:
        if k not in photos: continue
        ok, Xc = agree_mask(X, k); z = np.where(Xc[..., 2] > 0.2, Xc[..., 2], 1.0); f_ = Kf[k]; mx = (Xc[..., 0] / z * f_[0] + f_[2]).astype(np.float32); my = (Xc[..., 1] / z * f_[1] + f_[3]).astype(np.float32); H_, W_ = photos[k].shape[:2]
        ok &= (mx > 2) & (mx < W_ - 3) & (my > 2) & (my < H_ - 3); ok = ndi.binary_opening(ok, iterations=1)
        if ok.mean() < 0.1: continue
        col = cv2.remap(photos[k], mx, my, cv2.INTER_LINEAR).astype(np.float32); both = ok & got
        if got.any():
            if both.sum() < 50: continue
            col *= np.clip(np.median(tex[both], 0) / np.maximum(np.median(col[both], 0), 1.0), 0.7, 1.4)
        new = ok & ~got; tex[new] = col[new]; got |= new; used.append(k)
        if got.mean() > 0.97: break
    p["photo_frac"] = float(got.mean()); p["used"] = used
    if got.mean() > 0.5 and not got.all(): tex = cv2.inpaint(np.clip(tex, 0, 255).astype(np.uint8), (~got).astype(np.uint8), 5, cv2.INPAINT_TELEA).astype(np.float32)
    p["tex"] = np.clip(tex, 0, 255).astype(np.uint8); p["got"] = got

# 4) 상자마다: 지킬 조건을 보고 → 판(면 다섯의 텍스쳐를 한 장에) · 원래 면 지우기
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); nsheet = len(res["sheets"]); done = []
def rc_scene(parts):
    sc = o3d.t.geometry.RaycastingScene()
    for v_, f_ in parts:
        if len(f_): sc.add_triangles(o3d.core.Tensor(np.asarray(v_, np.float32)), o3d.core.Tensor(np.asarray(f_, np.uint32)))
    return sc
sheets0 = [(s_["v"], s_["f"]) for s_ in (np.load(f_) for f_ in sorted(glob.glob(os.path.join(src, "sheet_*.npz"))))]
for bi, b in enumerate(boxes):
    fs = [p for p in plan if p["box"] == bi]; ax = np.array(b["ax"]); cen = np.array(b["center"]); hx, hy = np.array(b["size"]) / 2; zt = b["ztop"]; rel = c[:, :2] - cen; lx, ly = rel @ ax[0], rel @ ax[1]
    b["photo_frac"] = [round(p["photo_frac"], 2) for p in fs]                          # 윗면, 옆면 넷
    if fs[0]["photo_frac"] < 0.5 or max(p["photo_frac"] for p in fs[1:]) < 0.5: b["why"] = "윗면과 옆면 하나에도 사진이 절반 넘게 덮이지 않음"; skipped.append(b); continue      # 상자가 틀리면 모든 면에서 깊이가 안 맞음. 한두 면만 덜 덮인 것은 가려진 것 → 그 면만 단색
    kill = ~drop & (np.abs(lx) < hx + MARG) & (np.abs(ly) < hy + MARG) & (c[:, 2] > ZF + 0.03) & (c[:, 2] < zt + MARG)
    vs, fcs, uvs, base = [], [], [], 0; Ht = max(p["tex"].shape[0] for p in fs); Wt = sum(p["tex"].shape[1] + 4 for p in fs); atlas = np.zeros((Ht, Wt, 3), np.uint8); x0 = 2
    med = np.median(np.vstack([p["tex"][p["got"]] for p in fs if p["got"].any()]), 0)
    for p in fs:
        t_ = p["tex"] if p["photo_frac"] > 0.5 else np.tile(med.astype(np.uint8), p["tex"].shape[:2] + (1,)); th_, tw = t_.shape[:2]      # 안 보인 면은 상자의 가운데 색
        atlas[:th_, x0:x0 + tw] = t_; atlas[:th_, x0 - 2:x0] = t_[:, :1]; atlas[:th_, x0 + tw:x0 + tw + 2] = t_[:, -1:]; atlas[th_:, x0 - 2:x0 + tw + 2] = atlas[th_ - 1:th_, x0 - 2:x0 + tw + 2]
        O, U, W_ = p["O"], p["U"], p["W"]; v = np.array([O, O + U * p["wu"], O + U * p["wu"] + W_ * p["hv"], O + W_ * p["hv"]]) + p["N"] * 0.002
        uv = np.array([[x0 / Wt, 1.0], [(x0 + tw) / Wt, 1.0], [(x0 + tw) / Wt, 1 - th_ / Ht], [x0 / Wt, 1 - th_ / Ht]]); tri = np.array([[0, 1, 2], [0, 2, 3]]) if np.cross(U, W_) @ p["N"] > 0 else np.array([[0, 2, 1], [0, 3, 2]])
        vs.append(v); fcs.append(tri + base); uvs.append(uv); base += 4; x0 += tw + 4
    bv, bf = np.vstack(vs), np.vstack(fcs)
    # 지킴: 이 상자를 본 깊이 점이 결과물 면에서 얼마나 떨어져 있나 (전: 원래 면 · 후: 상자 + 남은 면)
    P = []
    for k in sorted({k for p in fs for k in p["used"]})[:10]:
        D = depth(k); vv, uu = np.nonzero(D[::2, ::2] > 0.2); zz = D[::2, ::2][vv, uu]; Xw = np.stack([(uu * 2 - cx) / fx * zz, (vv * 2 - cy) / fy * zz, zz], 1) @ T[k][:3, :3].T + T[k][:3, 3]; r2 = Xw[:, :2] - cen
        P.append(Xw[(np.abs(r2 @ ax[0]) < hx + 0.08) & (np.abs(r2 @ ax[1]) < hy + 0.08) & (Xw[:, 2] > ZF + 0.05) & (Xw[:, 2] < zt + 0.08)])
    P = np.vstack(P).astype(np.float32) if P else np.zeros((0, 3), np.float32)
    if len(P) > 200:
        d0 = rc_scene([(V, F[~drop])] + sheets0).compute_distance(o3d.core.Tensor(P)).numpy(); d1 = rc_scene([(V, F[~(drop | kill)])] + sheets0 + [(bv, bf)]).compute_distance(o3d.core.Tensor(P)).numpy()
        b["depth_dist_cm"] = [round(float(np.minimum(d0, 0.05).mean()) * 100, 2), round(float(np.minimum(d1, 0.05).mean()) * 100, 2)]
        if b["depth_dist_cm"][1] > b["depth_dist_cm"][0] * GUARD: b["why"] = "상자로 바꾸면 깊이와 더 어긋남"; skipped.append(b); continue
    drop |= kill; b["faces_removed"] = int(kill.sum()); b["views"] = sorted({k for p in fs for k in p["used"]})
    cv2.imwrite(os.path.join(out, f"sheet_{nsheet:03d}.jpg"), atlas[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92]); np.savez(os.path.join(out, f"sheet_{nsheet:03d}.npz"), v=bv.astype(np.float32), f=bf, uv=np.vstack(uvs).astype(np.float32))
    res["sheets"].append(dict(kind="box", center=b["center"], size=b["size"], top=b["top"])); nsheet += 1; done.append(b)
clean = lambda b: {k_: v_ for k_, v_ in b.items() if k_ not in ("ax", "ztop")}
for b in done: print("  바꿈", clean(b))
for b in skipped:
    if "photo_frac" in b: print("  되돌림", clean(b))
res["boxes"] = [clean(b) for b in done]; res["boxes_skipped"] = [clean(b) for b in skipped]; res["boxes_s"] = round(time.time() - t0, 1); np.save(os.path.join(out, "visual_drop.npy"), drop)
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float); print(f"상자로 바꿈 {len(done)} · 끝 {time.time() - t0:.0f}초")
