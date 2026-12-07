"""칠판 같은 '서 있는 평평한 판'을 곧은 직사각형 판 + 사진 텍스쳐로 바꿈 (기울기는 잰 그대로 둠). 기존 판 결과(vt 출력)에 더함.
조건: 넓이 ≥ 0.4 m² · 평면에서 벗어난 정도(95%) ≤ 1.5 cm · 직사각형과 겹침 ≥ 0.8 · 바닥에서 30 cm 넘게 떠 있음 (벽 조각이 아님).
python vt_boards.py <작업> <vt 출력> <새 출력> [census.json]"""
import sys, os, json, math, shutil, glob, csv, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt
CELL, OFF = vt.CELL, vt.OFF
def axes(p):                                                    # 살짝 기운 판도 되게: e1 = 판 안의 수평, e2 = 판 안의 위쪽
    n = p["n"]
    if p["kind"] == "wall":
        e1 = np.cross([0, 0, 1.0], n); e1 /= np.linalg.norm(e1); return e1, np.cross(n, e1)
    return p["u"], np.cross(n, p["u"])
vt.plane_axes = axes
job, src, out = sys.argv[1:4]; cen = json.load(open(sys.argv[4] if len(sys.argv) > 4 else "census.json")); t0 = time.time()
pick = [r for r in cen if r["area"] >= 0.4 and r["res_p95_cm"] <= 1.5 and r["rect"] >= 0.8 and r["bottom_m"] >= 0.3 and min(r["w"], r["h"]) >= 0.4 and r["tilt_deg"] <= 8]
print("조건을 만족한 판:", len(pick), "/", len(cen))
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out)
G = vtc.read_prims(vtc.usd_path(job)); cam = vtc.cameras(job); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F)
od = np.array([[float(x) for x in r[:13]] for r in list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]])
q = od[:, 5:9]; ang = 2 * np.arccos(np.abs((q[1:] * q[:-1]).sum(1)).clip(0, 1)) / np.maximum(np.diff(od[:, 0]), 1e-4); lin = np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / np.maximum(np.diff(od[:, 0]), 1e-4)
ang, lin = np.r_[ang, ang[-1]], np.r_[lin, lin[-1]]; r = cam["row"]
cam["sharp"] = (1.0 / (1.0 + (ang[r] / 0.35) ** 2 + (lin[r] / 1.2) ** 2)).astype(np.float32).clip(0.15, 1); cam["Kf"] = od[r, 9:13]; cam["fxf"] = float(np.median(od[:, 9]))
dc = {}
def depth_cache(k):
    if k not in dc: dc[k] = vtc.read_depth(cam["depth"][k])
    return dc[k]
scene = vtc.Scene(vtc.base_parts(G, ("Visual",))); vids = list(range(len(cam["ids"]))); small = {}
drop = np.load(os.path.join(out, "visual_drop.npy")); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8")); nsheet = len(glob.glob(os.path.join(out, "sheet_*.npz"))); done = []
for b in pick:
    nf = np.array(b["n"], float); nf /= np.linalg.norm(nf); mu = np.array(b["center"], float); p = dict(n=nf, d=float(b["d"]), kind="wall", u=np.array([1.0, 0, 0])); e1, e2 = axes(p)
    off = c @ nf - p["d"]; near = (np.abs(off) < 0.02) & (n @ nf > 0.7) & (np.linalg.norm(c - mu, axis=1) < max(b["w"], b["h"]))
    x, y, w = c[near] @ e1, c[near] @ e2, ar[near]; g = 0.02; xa, ya = x.min(), y.min(); W, H = int((x.max() - xa) / g) + 1, int((y.max() - ya) / g) + 1
    occ = np.zeros((H, W)); np.add.at(occ, (((y - ya) / g).astype(int), ((x - xa) / g).astype(int)), w); m = occ > g * g * 0.3
    core = m[int(H * .3):int(H * .7)].mean(0) > 0.5; cols = np.nonzero(core)[0]; rows = np.nonzero(m[:, cols.min():cols.max() + 1].mean(1) > 0.5)[0]      # 절반 넘게 찬 줄 · 열 = 판의 네 변
    x0, x1, y0, y1 = xa + cols.min() * g, xa + (cols.max() + 1) * g, ya + rows.min() * g, ya + (rows.max() + 1) * g
    ch = dict(x0=x0 - 0.1, y0=y0 - 0.1, nx=int(math.ceil((x1 - x0 + 0.2) / CELL)), ny=int(math.ceil((y1 - y0 + 0.2) / CELL)), own=(x0 - 0.1, y0 - 0.1, 50.0, np.ones((1, 1), int), 1))
    vt.classify(p, ch, scene, []); ch["fillc"] = vt.fill_candidates(p, ch); views, thr, seen, agree = vt.view_pass(p, ch, cam, vids, depth_cache); vt.decide_fill(p, ch, thr, seen, agree); vt.clean_mask(ch)
    xs, ys = ch["x0"] + (np.arange(ch["nx"]) + .5) * CELL, ch["y0"] + (np.arange(ch["ny"]) + .5) * CELL; R = ((ys >= y0) & (ys <= y1))[:, None] & ((xs >= x0) & (xs <= x1))[None, :]
    filled = float((ch["sup"] & R).sum() / R.sum())
    ch["sup"] = R & (np.abs(ch["tback"]) < 0.05); fm = np.zeros(R.shape, np.uint8); fm[R & ~ch["sup"]] = 2; ch["fmode"] = fm; ch["zone"] = np.zeros(R.shape, bool)       # 직사각형 전체가 판 (빈 칸은 주변 색)
    vt.select_views(p, ch, cam, views, small)
    need = set(ch["views"]) | set(k for k, _ in ch["held"]); fr = vt.read_frames(cam["video"], [cam["row"][k] for k in need]); photos = {k: fr[int(cam["row"][k])] for k in need if int(cam["row"][k]) in fr}
    vt.bake(p, ch, cam, photos, small)
    xy = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]); v = (nf * (p["d"] + OFF))[None] + xy[:, :1] * e1 + xy[:, 1:] * e2                                 # 꼭짓점 4개 — 곧은 변
    uv = np.c_[(xy[:, 0] - ch["x0"]) / (ch["nx"] * CELL), (xy[:, 1] - ch["y0"]) / (ch["ny"] * CELL)]; f = np.array([[0, 1, 2], [0, 2, 3]])
    cx, cy = c @ e1, c @ e2; inside = (cx > x0 + .01) & (cx < x1 - .01) & (cy > y0 + .01) & (cy < y1 - .01)
    kill = inside & ((np.abs(off) < 0.012) | ((n @ nf > 0.5) & (np.abs(off) < 0.03))); drop |= kill
    cv2.imwrite(os.path.join(out, f"sheet_{nsheet:03d}.jpg"), ch["tex"][:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90]); np.savez(os.path.join(out, f"sheet_{nsheet:03d}.npz"), v=v.astype(np.float32), f=f, uv=uv.astype(np.float32))
    info = dict(kind="board", n=nf.tolist(), d=p["d"], area=round(float((x1 - x0) * (y1 - y0)), 2), size_m=[round(x1 - x0, 2), round(y1 - y0, 2)], tilt_deg=b["tilt_deg"], support_in_rect=round(filled, 2), photo_frac=round(ch["photo_frac"], 2),
                views=len(ch["views"]), score=ch["score"], rolled_back=ch["rolled_back"], faces_removed=int(kill.sum()), holes=[], fill_photo_m2=0.0, fill_color_m2=round(float((fm == 2).sum() * CELL * CELL), 2), offplane_m2=0, reverted_m2=round(ch.get("reverted_m2", 0.0), 2))
    res["sheets"].append(info); done.append(info); nsheet += 1; print(info)
np.save(os.path.join(out, "visual_drop.npy"), drop); res["boards"] = done; res["boards_s"] = round(time.time() - t0, 1)
json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); print("걸린 시간", res["boards_s"], "초")
