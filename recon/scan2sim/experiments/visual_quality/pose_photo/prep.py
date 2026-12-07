"""바닥 측정 준비 (스크래치 harness 의 prep.py 를 경로만 바꿔 옮김; 자료는 읽기만): vt.py 의 함수로 가장 큰 바닥 조각을 다시 만들고
state.pkl + 후보 사진 frames/ 를 <WORK> 에 씀.   python prep.py [다른 후보 수, 기본 46]
환경 변수: S2S_LAB_JOB (작업 폴더), POSE_PHOTO_WORK (쓸 곳)."""
import sys, os, json, pickle, csv, time, math
import numpy as np, cv2
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import vtc, vt
from scipy import ndimage as ndi
HERE = os.environ["POSE_PHOTO_WORK"]; os.makedirs(os.path.join(HERE, "frames"), exist_ok=True)
JOB = os.environ["S2S_LAB_JOB"]
CELL, TPC = vt.CELL, vt.TPC
t0 = time.time()
G = vtc.read_prims(vtc.usd_path(JOB)); cam = vtc.cameras(JOB)
V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); planes, th = vt.find_planes(c, n, ar, print)
rows = list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]
od = np.array([[float(x) for x in r[:13]] for r in rows])
q = od[:, 5:9]; dq = np.abs((q[1:] * q[:-1]).sum(1)).clip(0, 1); ang = 2 * np.arccos(dq) / np.maximum(np.diff(od[:, 0]), 1e-4)
lin = np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / np.maximum(np.diff(od[:, 0]), 1e-4)
ang = np.r_[ang, ang[-1]]; lin = np.r_[lin, lin[-1]]
r = cam["row"]; cam["sharp"] = (1.0 / (1.0 + (ang[r] / 0.35) ** 2 + (lin[r] / 1.2) ** 2)).astype(np.float32).clip(0.15, 1)
cam["Kf"] = od[r, 9:13]; cam["fxf"] = float(np.median(od[:, 9]))
cam["ang"] = ang[r]; cam["lin"] = lin[r]
dc = {}
def depth_cache(k):
    if k not in dc: dc[k] = vtc.read_depth(cam["depth"][k])
    return dc[k]
scene = vtc.Scene(vtc.base_parts(G, ("Visual",)))
vids = list(range(len(cam["ids"]))); small_cache = {}
fl = [p for p in planes if p["kind"] == "horiz" and p["n"][2] > 0 and abs(p["d"]) <= 0.15]
print("floor planes:", [(p["d"], p["area"]) for p in fl])
p = fl[0]; chs = vt.chunks(p, c, n, ar); print("chunks", [(ch["nx"], ch["ny"]) for ch in chs])
work = []
for ch in chs:
    vt.classify(p, ch, scene, planes); ch["fillc"] = vt.fill_candidates(p, ch)
    if ch["sup"].sum() * CELL * CELL < 0.8: continue
    views, thr, seen, agree = vt.view_pass(p, ch, cam, vids, depth_cache)
    vt.decide_fill(p, ch, thr, seen, agree); vt.clean_mask(ch); vt.select_views(p, ch, cam, views, small_cache)
    work.append((ch, views))
ch, views = max(work, key=lambda w: w[0]["sup"].sum())
ny, nx = ch["sup"].shape; N = ny * nx
print("chunk", nx, ny, "texels", nx * TPC, ny * TPC, "selected", len(ch["views"]), "area", (ch["sup"] | (ch["fmode"] > 0)).sum() * CELL * CELL, "t", round(time.time() - t0, 1))
# extra candidates (not selected): same validity rule as select_views, then offplane check as the pipeline would do
sel = list(ch["views"]); cands = []
for k, idx, qv, st in views:
    ok = (ch["sup"].ravel()[idx] & (st == 1))
    if ok.sum() >= 1250 and k not in sel: cands.append((float(qv[ok].sum()), k, idx[ok], qv[ok]))
print("views with >=0.5 m2 valid floor (not selected):", len(cands))
cands.sort(key=lambda r_: -r_[0]); extra = {}
NEXTRA = int(sys.argv[1]) if len(sys.argv) > 1 else 46
for s, k, idx, qv in cands:
    if cam["sharp"][k] < 0.5: continue
    if all(abs(k - k2) >= 6 for k2 in extra) and all(abs(k - k2) >= 4 for k2 in sel):
        bad = vt.offplane(p, ch, cam, k, small_cache).ravel()[idx]
        v = np.zeros(N, bool); v[idx[~bad]] = True
        if v.sum() >= 1250: extra[k] = v.reshape(ny, nx)
    if len(extra) >= NEXTRA: break
print("extra candidates", sorted(extra))
qmap = {}
for k, idx, qv, st in views:
    if k in sel or k in extra:
        m = np.zeros(N, np.float32); m[idx] = qv; qmap[k] = m.reshape(ny, nx)
held = [k for k, _ in ch["held"]]
need = sorted(set(sel) | set(extra) | set(held))
fr = vt.read_frames(cam["video"], [cam["row"][k] for k in need])
photos = {k: fr[int(cam["row"][k])] for k in need if int(cam["row"][k]) in fr}
print("frames read", len(photos), "of", len(need), "size", next(iter(photos.values())).shape, "t", round(time.time() - t0, 1))
for k, im in photos.items(): cv2.imwrite(os.path.join(HERE, "frames", f"{k:05d}.png"), im[:, :, ::-1])
# bake with the pipeline, recording each align() result
TA = {}; order = [k for k in ch["views"] if (ch["label"] == k).any() and k in photos]; it = iter(order); _al = vt.align
def rec(photo, H, refc, mask):
    k = next(it); Ta, sh = _al(photo, H, refc, mask); TA[k] = (Ta, sh); return Ta, sh
vt.align = rec; vt.bake(p, ch, cam, photos, small_cache); vt.align = _al
al = {k: v for k, v in TA.items() if v[1]}
print("aligned", len(al), "mean shift cm", round(float(np.mean([v[1] for v in al.values()])) * CELL * 100, 2) if al else 0, "score", ch["score"], "rolled_back", ch["rolled_back"], "reverted", ch["reverted_m2"])
cv2.imwrite(os.path.join(HERE, "repro_tex.jpg"), ch["tex"][:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])
keep = sorted(photos)
state = dict(p={k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in p.items()},
             planes=[{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in q_.items()} for q_ in planes],
             ch={k: ch[k] for k in ("x0", "y0", "nx", "ny", "sup", "label", "views", "valid", "ref", "tback", "fmode", "zone", "mine", "front")},
             held=held, extra=extra, qmap=qmap, TA={k: (v[0], v[1]) for k, v in TA.items()},
             cam=dict(T={k: cam["T"][k] for k in keep}, Kf={k: cam["Kf"][k] for k in keep}, K=cam["K"], t={k: float(cam["t"][k]) for k in keep},
                      sharp={k: float(cam["sharp"][k]) for k in keep}, ang={k: float(cam["ang"][k]) for k in keep}, lin={k: float(cam["lin"][k]) for k in keep}, fxf=cam["fxf"]))
pickle.dump(state, open(os.path.join(HERE, "state.pkl"), "wb"))
print("selected", sel); print("TA", {k: (round(float(-v[0][0, 2] / TPC * 2), 2), round(float(-v[0][1, 2] / TPC * 2), 2)) for k, v in al.items()}, "(cm, x right / y down)")
print("done", round(time.time() - t0, 1))
