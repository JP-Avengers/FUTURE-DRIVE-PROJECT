"""기둥 옆면 A: 실제 사진을 면에 펴서 가로 줄별 밝기를 재고, 판 텍스쳐(여러 판)와 견줌.  python photo_profile.py <작업> <dbg 가 든 출력> <견줄 출력...>"""
import sys, os, glob, json, csv
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, vt
job, dbg, outs = sys.argv[1], sys.argv[2], sys.argv[3:]; cam = vtc.cameras(job)
od = np.array([[float(x) for x in r[:13]] for r in list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]])
z = next(np.load(f) for f in sorted(glob.glob(dbg + "/dbg_*.npz")) if np.load(f)["n"][0] < -0.9); B = z["box"]; ny, nx = B.shape
p = dict(n=z["n"], d=float(z["d"]), kind="wall"); ch = dict(x0=float(z["x0"]), y0=float(z["y0"]), nx=nx, ny=ny); xs = ch["x0"] + (np.arange(nx) + .5) * 0.02; ys = ch["y0"] + (np.arange(ny) + .5) * 0.02
ks = [251, 246, 243, 329]; fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); prof = {}
cell = lambda im: cv2.resize(im.astype(np.float32).mean(-1), (nx, ny), interpolation=cv2.INTER_AREA)[::-1]
for k in ks:
    r = int(cam["row"][k]); H = vt.homography(p, ch, cam["T"][k], od[r, 9:13]); prof["사진 %d" % k] = cell(vt.warp(fr[r], H, (nx * vt.TPC, ny * vt.TPC), (0, 0, nx * vt.TPC, ny * vt.TPC)))
for o in outs:
    res = json.load(open(o + "/result.json", encoding="utf-8"))["sheets"]; i = next(i for i, s in enumerate(res) if abs(s["d"] - p["d"]) < 0.005 and s["n"][0] < -0.9)
    prof[os.path.basename(o).replace("vt_out_", "")] = cell(cv2.imread(o + f"/sheet_{i:03d}.jpg")[:, :, ::-1])
cols = np.nonzero(B.any(0))[0]
for name, rr in (("높이 1.2~2.4 m", (ys > 1.2) & (ys < 2.4)),):
    print(name); print("  x(m)  | " + " | ".join(prof))
    for c in range(cols.min(), cols.max() + 1, 2): print(f"  {xs[c]:+.2f} | " + " | ".join(f"{prof[k][rr, c].mean():{max(5, len(k))}.0f}" for k in prof))
print("세로 (x = 면 가운데 -3.15 둘레 10 cm): 높이별"); c0 = np.abs(xs + 3.15) < 0.05
for y0 in (0.6, 1.0, 1.4, 1.8, 2.2, 2.5, 2.7, 2.8): rr = np.abs(ys - y0) < 0.05; print(f"  z {y0:.1f} | " + " | ".join(f"{prof[k][rr][:, c0].mean():{max(5, len(k))}.0f}" for k in prof))
