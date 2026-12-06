"""SIFT features on video frames (960x720) lifted to 3D with the keyframe LiDAR depth. Parallel over chunks of the video."""
import os, sys, time, numpy as np, cv2
SW, SH = 960, 720

def _chunk(args):
    video, rows, depth_paths, Kfull, nfeat, ks = args
    cv2.setNumThreads(1); sift = cv2.SIFT_create(nfeatures=nfeat, contrastThreshold=0.03)
    cap = cv2.VideoCapture(video); r0 = int(rows[0]); i = 0
    if r0 > 60:
        cap.set(cv2.CAP_PROP_POS_FRAMES, r0 - 30); i = int(round(cap.get(cv2.CAP_PROP_POS_FRAMES)))
        if i > r0 or i < 0: cap.release(); cap = cv2.VideoCapture(video); i = 0
    out = []
    for k, r, dp, kf in zip(ks, rows, depth_paths, Kfull):
        r = int(r)
        while i < r: cap.grab(); i += 1
        if i == r: ok, f = cap.read(); i += 1; last = f if ok else None
        else: ok, f = last is not None, last                     # two keyframes on the same video row
        if not ok: out.append((k, None)); continue
        g = cv2.cvtColor(cv2.resize(f, (SW, SH), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        kp, des = sift.detectAndCompute(g, None)
        if des is None or len(kp) == 0: out.append((k, None)); continue
        xy = np.array([p.pt for p in kp], np.float32); sz = np.array([p.size for p in kp], np.float32)
        D = cv2.imread(dp, cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0; h, w = D.shape; s = w / SW
        ud, vd = (xy[:, 0] + .5) * s - .5, (xy[:, 1] + .5) * s - .5
        u0, v0 = np.floor(ud).astype(int), np.floor(vd).astype(int); inb = (u0 >= 1) & (v0 >= 1) & (u0 < w - 2) & (v0 < h - 2)
        u0c, v0c = np.clip(u0, 1, w - 3), np.clip(v0, 1, h - 3); a, b = ud - u0c, vd - v0c
        q = np.stack([D[v0c, u0c], D[v0c, u0c + 1], D[v0c + 1, u0c], D[v0c + 1, u0c + 1]], 1)
        z = q[:, 0] * (1 - a) * (1 - b) + q[:, 1] * a * (1 - b) + q[:, 2] * (1 - a) * b + q[:, 3] * a * b
        nb = np.stack([D[v0c + dv, u0c + du] for dv in (-1, 0, 1, 2) for du in (-1, 0, 1, 2)], 1)   # 4x4 neighbourhood
        rng4 = nb.max(1) - nb.min(1); val4 = (nb > 0.2).all(1); rng2 = q.max(1) - q.min(1); val2 = (q > 0.2).all(1)
        keep = inb & val2 & (rng2 < 0.02 + 0.04 * z) & (z < 4.5)
        fx, fy, cx, cy = kf * (SW / 1920.0)                       # per-frame intrinsics at 960x720 (same pixel-centre convention as the engine: scale only)
        X = np.stack([(xy[:, 0] - cx) / fx * z, (xy[:, 1] - cy) / fy * z, z], 1).astype(np.float32)
        des = des / (np.abs(des).sum(1, keepdims=True) + 1e-7); des = np.sqrt(des)                 # RootSIFT
        des8 = np.clip(np.round(des * 512), 0, 255).astype(np.uint8)
        smooth = val4 & (rng4 < 0.03 + 0.06 * z)
        out.append((k, dict(xy=xy[keep], sz=sz[keep], X=X[keep], des=des8[keep], smooth=smooth[keep], n_all=len(kp))))
    cap.release(); return out

def extract(d, ks, cache=None, workers=4, nfeat=1500, log=print):
    """-> list (len N) of dict or None for keyframes ks"""
    if cache and os.path.exists(cache):
        z = np.load(cache, allow_pickle=True); return list(z["F"])
    from multiprocessing import Pool
    ks = np.asarray(ks); n = len(ks); cs = max(8, int(np.ceil(n / (workers * 6)))); jobs = []
    for a in range(0, n, cs):
        kk = ks[a:a + cs]; jobs.append((d["video"], d["row"][kk], [d["fr"]["depth"][k] for k in kk], d["Kfull"][kk], nfeat, kk))
    t0 = time.time(); F = [None] * len(d["t"])
    with Pool(workers) as pool:
        for res in pool.imap_unordered(_chunk, jobs):
            for k, f in res: F[int(k)] = f
    log(f"features: {n} frames, {time.time() - t0:.0f}s, median kept {np.median([len(F[k]['xy']) for k in ks if F[k] is not None]):.0f}")
    if cache: np.savez_compressed(cache, F=np.array(F, dtype=object))
    return F

if __name__ == "__main__":
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
    d = s2c.load(sys.argv[1]); N = len(d["t"]); step = int(sys.argv[3]) if len(sys.argv) > 3 else 1
    F = extract(d, np.arange(0, N, step), cache=sys.argv[2], workers=int(sys.argv[4]) if len(sys.argv) > 4 else 4)
    n = [len(f["xy"]) for f in F if f is not None]; print("frames with feats", len(n), "kept pct", np.percentile(n, [5, 25, 50, 75, 95]), "all", np.median([f["n_all"] for f in F if f is not None]))
    # seek check: compare a few frames with sequential reading
    if len(sys.argv) > 5:
        ks = [300, 900, 1500]; fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks]); sift = cv2.SIFT_create(nfeatures=1500, contrastThreshold=0.03)
        for k in ks:
            g = cv2.cvtColor(cv2.resize(fr[int(d["row"][k])][:, :, ::-1], (SW, SH), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY); kp, _ = sift.detectAndCompute(g, None)
            print(k, "seq n_all", len(kp), "par n_all", F[k]["n_all"])
