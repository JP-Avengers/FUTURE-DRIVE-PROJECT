"""시험: '먼저 본 것이 이김' — 이미 15초 넘게 전에 만든 면이 있는 자리는 다시 합치지 않음 (여러 번 지나가며 어긋난 관측이 겹쳐 물체가 뭉개지는 것 방지).
깊이 그림에서 그런 화소를 지운 맵 폴더를 만들고, 엔진의 메쉬 만들기를 그대로 돌림.  python firstwins.py <작업> <출력 폴더> [허용 m=0.25] [쉬는 시간 s=15]"""
import sys, os, json, shutil, time, numpy as np, cv2
import vtc
from scan2sim import stray_mesh, stray_quality, stray_fix

def mask_map(mp, bd, sub, tol=0.25, gap=15.0, vox=0.04, log=print):
    fr = stray_mesh.read_map(mp); info, _ = stray_quality._pose_fix(mp, bd)
    P = stray_fix.apply_fix(fr["times"], fr["poses"], info) if info else fr["poses"]
    w, h, fx, fy, cx, cy = fr["intrinsic"]; kf = os.path.join(sub, "keyframes")
    for d in ("rgb", "depth", "calib"): os.makedirs(os.path.join(kf, d), exist_ok=True)
    shutil.copy(os.path.join(mp, "trajectory_camera_optical.txt"), os.path.join(sub, "trajectory_camera_optical.txt"))
    u, v = np.meshgrid(np.arange(w), np.arange(h)); rx, ry = ((u - cx) / fx).astype(np.float32), ((v - cy) / fy).astype(np.float32)
    keys = np.zeros(0, np.int64); kt = np.zeros(0, np.float64); kp = np.zeros((0, 3), np.float32)     # 차지한 칸: 열쇠 · 처음 본 시각 · 중심
    order = np.argsort(fr["times"]); dropped = total = 0; K3 = np.ones((3, 3), np.uint8)
    for n, k in enumerate(order):
        i = fr["ids"][k]; t = fr["times"][k]; T = P[k]; R, c = T[:3, :3].astype(np.float32), T[:3, 3].astype(np.float32)
        D16 = cv2.imread(fr["depth"][k], cv2.IMREAD_UNCHANGED); D = D16.astype(np.float32) / 1000.0; valid = D > 0
        old = kt < t - gap
        red = np.zeros_like(valid)
        if old.any():
            X = (kp[old] - c) @ R; z = X[:, 2]; ok = z > 0.15
            uu, vv = np.round(X[ok, 0] / z[ok] * fx + cx).astype(int), np.round(X[ok, 1] / z[ok] * fy + cy).astype(int); zz = z[ok]
            inb = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
            zb = np.full((h, w), np.inf, np.float32); np.minimum.at(zb, (vv[inb], uu[inb]), zz[inb])
            zb = cv2.erode(zb, K3)                                       # 가까운 값으로 3×3 번짐 (구멍 메움)
            red = valid & np.isfinite(zb) & (np.abs(D - zb) < tol)
        Dm = D16.copy(); Dm[red] = 0
        cv2.imwrite(os.path.join(kf, "depth", f"{i}.png"), Dm)
        for d, e in (("rgb", "jpg"), ("calib", "yaml")):
            dst = os.path.join(kf, d, f"{i}.{e}")
            if not os.path.exists(dst): shutil.copy(os.path.join(mp, "keyframes", d, f"{i}.{e}"), dst)
        dropped += int(red.sum()); total += int(valid.sum())
        new = valid & ~red
        if new.any():
            z = D[new]; Xc = np.stack([rx[new] * z, ry[new] * z, z], 1); Xw = Xc @ R.T + c
            q = np.floor(Xw / vox).astype(np.int64); key = (q[:, 0] + 100000) * 400000000000 + (q[:, 1] + 100000) * 200000 + (q[:, 2] + 100000)
            key, first = np.unique(key, return_index=True); fresh = ~np.isin(key, keys)
            if fresh.any():
                keys = np.r_[keys, key[fresh]]; kt = np.r_[kt, np.full(int(fresh.sum()), t)]; kp = np.vstack([kp, ((q[first][fresh] + 0.5) * vox).astype(np.float32)])
    log(f"깊이 화소 {total:,} 가운데 {dropped:,} ({100 * dropped / max(total, 1):.0f}%) 는 이미 만든 자리라 다시 합치지 않음 · 차지한 칸 {len(keys):,}")
    fixed = {round(float(t), 6): T for t, T in zip(fr["times"], P)}
    return lambda times, poses: (np.array([fixed[round(float(t), 6)] for t in times]), dict(method="given", applied=True, status="applied", steps=[])), dropped / max(total, 1)

if __name__ == "__main__":
    job, out = sys.argv[1], sys.argv[2]; tol = float(sys.argv[3]) if len(sys.argv) > 3 else 0.25; gap = float(sys.argv[4]) if len(sys.argv) > 4 else 15.0
    t0 = time.time(); pf, frac = mask_map(os.path.join(job, "input_map"), os.path.join(job, "build"), os.path.join(out, "map"), tol, gap); t1 = time.time()
    meta = stray_mesh.build(os.path.join(out, "map"), os.path.join(out, "build"), log=lambda s: None, pose_fix=pf, capture=None)
    print("가리기", round(t1 - t0, 1), "초 · 메쉬", round(time.time() - t1, 1), "초 · 삼각형", meta["triangles"])
