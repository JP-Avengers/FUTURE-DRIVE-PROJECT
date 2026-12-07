"""의자를 '가장 잘 본 한 구간'의 깊이만으로 다시 만든 메쉬로 바꿈 (다른 모형을 넣지 않음 — 스캔한 깊이 그대로).
python vt_chairs.py <작업> <vt 출력(바탕)> <새 출력> [--dry] [--people=처음-끝,...]
까닭 (one_segment/RESULT.md): 12분 전체를 합친 의자는 면의 25 ~ 39 % 가 실제 깊이에 없는 헛면이다(지나갈 때마다 몇 cm 어긋나게 겹침). 한 구간만 합치면 3 ~ 4 %.
찾는 법: 위를 보는 깊이 점을 위에서 내려다본 지도에서, 앉는 면 높이(36 ~ 54 cm)에 있는 작은 덩어리(0.05 ~ 0.35 m², 긴 변 0.7 m 아래) = 의자 후보. 상자 · 책장 자리는 뺌.
만드는 법: 의자 둘레(반경 0.6 m · 바닥 3 cm ~ 1.25 m)를 가장 많이 본 한 구간(30초까지)의 키프레임만 1 cm 칸으로 합침 → 그 메쉬에서 이미 곧은 판(책상 윗판 · 상자 · 벽)에 닿은 면은 빼고, 둘레 밖으로 이어지지 않는 덩어리(= 의자)만 가져옴.
 원래 면은 그 구간의 깊이로 셋으로 나눔: 맞음(같은 면 — 새 메쉬가 대신함) · 뚫림(카메라가 그 자리를 지나 뒤를 봄 — 헛면) → 둘 다 지움 / 가려졌거나 못 본 면(의자 뒤쪽) → 남김.
지키는 것: 그 구간의 깊이 점이 결과물 면에서 떨어진 평균 거리가 나빠지면 되돌림. 새 메쉬가 0.25 m² 가 안 되거나 구간이 15장이 안 되면 건너뜀."""
import sys, os, json, math, shutil, time, glob
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, open3d as o3d, vtc, vt, facebake
from scipy import ndimage as ndi
opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)
job, src, out = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; DRY = "--dry" in sys.argv; t0 = time.time()
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); drop = np.load(os.path.join(src, "visual_drop.npy")); ZF = float(np.median(G["FloorFill"][0][:, 2])) if "FloorFill" in G else 0.0
res = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); cam0 = vtc.cameras(job); N = len(cam0["T"]); KI = np.arange(N); people = np.zeros(N, bool)
for r_ in opt("people", "").split(","):
    if r_: people |= (KI >= int(r_.split("-")[0])) & (KI <= int(r_.split("-")[1]))
fl = [s_ for s_ in res["sheets"] if s_.get("kind") == "horiz" and abs(s_["n"][2]) > 0.9 and abs(s_["d"]) < 0.3]; ZFL = float(max(fl, key=lambda s_: s_.get("area", 0))["d"]) * float(np.sign(max(fl, key=lambda s_: s_.get("area", 0))["n"][2])) if fl else ZF
B = facebake.Baker(job, people); T = B.T; w, h, fx, fy, cx, cy = B.w, B.h, B.fx, B.fy, B.cx, B.cy; uu, vv = np.meshgrid(np.arange(w), np.arange(h))
RES, S0, S1, RAD, ZTOP, VOX, TOL, FMIN, AMIN = 0.01, 0.36, 0.54, 0.60, 1.25, 0.01, 0.03, 15, 0.25       # 지도 칸 · 앉는 면 높이 범위 · 둘레 반경 · 높이 · 합치는 칸 · 깊이 맞음 · 구간 최소 장수 · 새 메쉬 최소 넓이

# 1) 앉는 면 높이의 위를 보는 깊이 점 → 의자 후보
Cc = T[:, :2, 3]; x0, y0 = Cc.min(0) - 1.5; x1, y1 = Cc.max(0) + 1.5; Wm, Hm = int((x1 - x0) / RES), int((y1 - y0) / RES); seat = np.zeros((Hm, Wm), np.float32); zsum = np.zeros((Hm, Wm), np.float32)
for k in range(0, N, 2):
    if people[k]: continue
    D = B.depth(k); X = np.stack([(uu - cx) / fx * D, (vv - cy) / fy * D, D], -1); ok = D > 0.2; dx = X[1:-1, 2:] - X[1:-1, :-2]; dy = X[2:, 1:-1] - X[:-2, 1:-1]; nn = np.cross(dx, dy); ln = np.linalg.norm(nn, axis=-1)
    good = ok[1:-1, 1:-1] & ok[1:-1, 2:] & ok[1:-1, :-2] & ok[2:, 1:-1] & ok[:-2, 1:-1] & (ln > 1e-9) & (np.abs(dx[..., 2]) < 0.03) & (np.abs(dy[..., 2]) < 0.03)
    P = X[1:-1, 1:-1][good]; nn = nn[good] / ln[good][:, None]; nn[(nn * P).sum(1) > 0] *= -1; P = P @ T[k][:3, :3].T + T[k][:3, 3]; nz_ = (nn @ T[k][:3, :3].T)[:, 2]
    m = (nz_ > 0.9) & (P[:, 2] > ZFL + S0) & (P[:, 2] < ZFL + S1) & (P[:, 0] > x0) & (P[:, 0] < x1 - RES) & (P[:, 1] > y0) & (P[:, 1] < y1 - RES); iy, ix = ((P[m, 1] - y0) / RES).astype(int), ((P[m, 0] - x0) / RES).astype(int)
    np.add.at(seat, (iy, ix), 1); np.add.at(zsum, (iy, ix), P[m, 2])
thr = max(3.0, 0.05 * float(np.percentile(seat[seat > 0], 95))) if (seat > 0).any() else 1e9; lab, k = ndi.label(ndi.binary_opening(ndi.binary_closing(seat > thr, iterations=2), iterations=3)); excl = []
for i, s_ in enumerate(res["sheets"]):
    if s_.get("kind") in ("shelf", "box", "desk"): v_ = np.load(os.path.join(src, f"sheet_{i:03d}.npz"))["v"]; excl.append((v_[:, 0].min() - 0.03, v_[:, 0].max() + 0.03, v_[:, 1].min() - 0.03, v_[:, 1].max() + 0.03, float(v_[:, 2].max())))
cands = []
for q in range(1, k + 1):
    reg = lab == q; area = reg.sum() * RES * RES; ys, xs = np.nonzero(reg); ctr = np.array([x0 + (xs.mean() + .5) * RES, y0 + (ys.mean() + .5) * RES]); (_, _), (rw, rh), _ = cv2.minAreaRect(np.c_[xs, ys].astype(np.float32)); sz = sorted([rw * RES, rh * RES]); zs = float(zsum[reg].sum() / max(seat[reg].sum(), 1))
    if not (0.05 <= area <= 0.35 and sz[1] <= 0.7 and sz[0] >= 0.2): continue
    if any(a < ctr[0] < b and e < ctr[1] < f and abs(zt - zs) < 0.06 for a, b, e, f, zt in excl): continue          # 상자 윗면 · 선반 · 책상 판 자체
    cands.append(dict(center=ctr, seat_cm=round((zs - ZFL) * 100, 1), area=round(float(area), 2)))
print(f"의자 후보 {len(cands)} · {time.time() - t0:.0f}초", flush=True)
for cd in cands: print("  후보", np.round(cd["center"], 2).tolist(), "앉는 면", cd["seat_cm"], "cm · 넓이", cd["area"])
if DRY: sys.exit()

# 2) 후보마다: 한 구간으로 다시 합침 → 원래 면 정리 → 지킴
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); done, undone = [], []; nex = len(glob.glob(os.path.join(out, "extra_*.npz")))
sheets0 = [(s_["v"], s_["f"]) for s_ in (np.load(f_) for f_ in sorted(glob.glob(os.path.join(src, "sheet_*.npz"))))] + [(e_["v"], e_["f"]) for e_ in (np.load(f_) for f_ in sorted(glob.glob(os.path.join(src, "extra_*.npz"))))]
def rc_scene(parts):
    sc = o3d.t.geometry.RaycastingScene()
    for v_, f_ in parts:
        if len(f_): sc.add_triangles(o3d.core.Tensor(np.asarray(v_, np.float32)), o3d.core.Tensor(np.asarray(f_, np.uint32)))
    return sc
clean = rc_scene(sheets0) if sheets0 else None; intr = o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)
for cd in cands:
    ctr = cd["center"]; info = dict(center=np.round(ctr, 2).tolist(), seat_cm=cd["seat_cm"]); ps = facebake.passes(B, ctr, RAD, ZFL + 0.05, ZFL + ZTOP, top=1)
    if not ps or len(ps[0]) < FMIN: info["why"] = "한 구간에 본 장수가 모자람"; undone.append(info); continue
    ks = [int(k_) for k_ in ps[0]]; info.update(frames=len(ks), kf=[ks[0], ks[-1]], seconds=round(float(B.cam["t"][ks[-1]] - B.cam["t"][ks[0]]), 1))
    vol = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=VOX, sdf_trunc=4 * VOX, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
    for k_ in ks:
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(np.ascontiguousarray(cv2.imread(B.cam["color"][k_])[:, :, ::-1])), o3d.geometry.Image(cv2.imread(B.cam["depth"][k_], cv2.IMREAD_UNCHANGED)), depth_scale=1000.0, depth_trunc=3.5, convert_rgb_to_intensity=False)
        vol.integrate(rgbd, intr, np.linalg.inv(T[k_]))
    m = vol.extract_triangle_mesh(); mv, mf, mc = np.asarray(m.vertices), np.asarray(m.triangles), np.asarray(m.vertex_colors); fc = mv[mf].mean(1)
    keep = (np.linalg.norm(fc[:, :2] - ctr, axis=1) < RAD) & (fc[:, 2] > ZFL + 0.03) & (fc[:, 2] < ZFL + ZTOP)
    if clean is not None and keep.any(): keep[np.flatnonzero(keep)] &= clean.compute_distance(o3d.core.Tensor(fc[keep].astype(np.float32))).numpy() > 0.025       # 이미 곧은 판으로 바뀐 면(책상 윗판 · 상자 · 벽 · 바닥)은 다시 넣지 않음
    mm = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(mv), o3d.utility.Vector3iVector(mf[keep])); cl, cn, ca = mm.cluster_connected_triangles(); cl, ca = np.asarray(cl), np.asarray(ca); fk = mf[keep]
    # 덩어리째로만 가져옴: 둘레의 가장자리(반경 끝 3 cm)에 닿은 덩어리는 의자가 아니라 밖으로 이어지는 것(책상 다리 · 옆판 · 벽) → 가져오지 않음.
    # (원통으로 그냥 잘라 오면 잘린 자리가 톱니로 보이고, 밖에 남은 원래 면과 이어지지 않는다 — 한 번 그렇게 나와서 고침)
    edge = np.linalg.norm(mv[:, :2] - ctr, axis=1) > RAD - 0.03; touch = np.zeros(len(ca), bool); np.logical_or.at(touch, cl, edge[fk].any(1)); kf = fk[(ca[cl] >= 0.03) & ~touch[cl]]
    used = np.unique(kf); remap = np.full(len(mv), -1); remap[used] = np.arange(len(used)); ev, ef, ec = mv[used].astype(np.float32), remap[kf], mc[used].astype(np.float32); tri = ev[ef]; earea = float(np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1).sum() / 2) if len(ef) else 0.0
    info["new_m2"] = round(earea, 2)
    if earea < AMIN: info["why"] = "한 구간으로 만든 면이 너무 적음"; undone.append(info); continue
    idx = np.flatnonzero(~drop & (np.linalg.norm(c[:, :2] - ctr, axis=1) < RAD) & (c[:, 2] > ZFL + 0.03) & (c[:, 2] < ZFL + ZTOP)); hit, thru, occ = facebake.pass_states(B, c[idx], ks, TOL)
    dnew = rc_scene([(ev, ef)]).compute_distance(o3d.core.Tensor(c[idx].astype(np.float32))).numpy()        # 바꾸는 것은 가져온 덩어리 둘레뿐: 새 면에서 3 cm 안의 원래 면(같은 면) · 12 cm 안의 헛면
    same = dnew < TOL; ghost = (thru >= 3) & (thru > 2 * hit) & (dnew < 0.12); kill = np.zeros(len(c), bool); kill[idx] = same | ghost
    info.update(old_m2=round(float(ar[idx].sum()), 2), same_m2=round(float(ar[idx][same].sum()), 2), ghost_m2=round(float(ar[idx][ghost & ~same].sum()), 2), kept_m2=round(float(ar[idx][~(same | ghost)].sum()), 2))
    P = []
    for k_ in ks[::max(1, len(ks) // 10)]:
        D = B.depth(k_); v2, u2 = np.nonzero(D[::2, ::2] > 0.2); zz = D[::2, ::2][v2, u2]; Xw = np.stack([(u2 * 2 - cx) / fx * zz, (v2 * 2 - cy) / fy * zz, zz], 1) @ T[k_][:3, :3].T + T[k_][:3, 3]; P.append(Xw[(np.linalg.norm(Xw[:, :2] - ctr, axis=1) < RAD - 0.05) & (Xw[:, 2] > ZFL + 0.05) & (Xw[:, 2] < ZFL + ZTOP - 0.05)])
    P = np.vstack(P).astype(np.float32)
    d0 = rc_scene([(V, F[~drop])] + sheets0).compute_distance(o3d.core.Tensor(P)).numpy(); d1 = rc_scene([(V, F[~(drop | kill)])] + sheets0 + [(ev, ef)]).compute_distance(o3d.core.Tensor(P)).numpy()
    info["depth_dist_cm"] = [round(float(np.minimum(d0, 0.05).mean()) * 100, 2), round(float(np.minimum(d1, 0.05).mean()) * 100, 2)]
    if info["depth_dist_cm"][1] > info["depth_dist_cm"][0]: info["why"] = "바꾸면 깊이와 더 어긋남"; undone.append(info); continue
    drop |= kill; np.savez(os.path.join(out, f"extra_{nex:03d}.npz"), v=ev, f=ef, c=ec); nex += 1; sheets0.append((ev, ef)); done.append(info); print("  바꿈", info, flush=True)
for i_ in undone: print("  안 바꿈", i_)
res["chairs"] = done; res["chairs_skipped"] = undone; res["chairs_s"] = round(time.time() - t0, 1); np.save(os.path.join(out, "visual_drop.npy"), drop)
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float); print(f"의자 바꿈 {len(done)} · 끝 {time.time() - t0:.0f}초")
