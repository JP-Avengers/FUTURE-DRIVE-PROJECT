"""전후 그림: 실제 사진 | 지금 | 후.  python cmpv.py <작업> <vt 출력> <그림.png> [키프레임 번호들 또는 n=6] [--no-sheets]"""
import sys, os, glob, json, math, numpy as np, cv2, vtc, vt
def scenes(job, out, sheets=True, backdrop=True):
    G = vtc.read_prims(vtc.usd_path(job)); before = vtc.Scene(vtc.base_parts(G))
    V, F, C = G["Visual"]; V = np.load(os.path.join(out, "visual_points.npy")) if sheets and os.path.exists(os.path.join(out, "visual_points.npy")) else V; drop = np.load(os.path.join(out, "visual_drop.npy"))        # visual_points.npy: 평면에 붙인 정점 (boards/vt_snap.py) if sheets and os.path.exists(os.path.join(out, "visual_drop.npy")) else np.zeros(len(F), bool)
    C = np.load(os.path.join(out, "visual_colors.npy")) if sheets and os.path.exists(os.path.join(out, "visual_colors.npy")) else C     # 색 맞춘 정점 색 (boards/vt_color.py)
    parts = [(V, F[~drop], C, None, -1)] + vtc.base_parts(G, ("FloorFill", "FloorPatch")); tex = []
    if backdrop:
        b = np.load(os.path.join(out, "backdrop.npz")); parts.append((b["v"], b["f"], b["c"], None, -1))
    if sheets:
        for p in sorted(glob.glob(os.path.join(out, "sheet_*.npz"))):
            s = np.load(p)
            if len(s["f"]) == 0: continue                                             # 비운 판
            tex.append(cv2.imread(p[:-4] + ".jpg")[:, :, ::-1]); parts.append((s["v"], s["f"], None, s["uv"], len(tex) - 1))
    for p in sorted(glob.glob(os.path.join(out, "extra_*.npz"))):          # 정점 색 메쉬를 더한 것 (boards/vt_chairs.py — 한 구간으로 다시 만든 의자)
        e = np.load(p); parts.append((e["v"], e["f"], e["c"], None, -1))
    return G, before, vtc.Scene(parts, tex)
def label(img, s):
    img = img.copy(); cv2.rectangle(img, (0, 0), (10 + 13 * len(s), 26), (0, 0, 0), -1); cv2.putText(img, s, (6, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA); return img
if __name__ == "__main__":
    job, out, png = sys.argv[1:4]; args = [a for a in sys.argv[4:] if not a.startswith("--")]
    G, before, after = scenes(job, out, sheets="--no-sheets" not in sys.argv)
    cam = vtc.cameras(job); N = len(cam["ids"]); W, H = 800, 600
    if "--big" in sys.argv: W, H = 1200, 900
    # 흰 화소: 키프레임 자리에서 본 것 (사람 눈높이) 전체 통계
    wb = wa = n = 0; diff = []
    for k in range(0, N, max(1, N // 150)):
        _, hb, _ = before.view(cam["T"][k], cam["K"], (160, 120)); ia, ha, _ = after.view(cam["T"][k], cam["K"], (160, 120))
        wb += (~hb).sum(); wa += (~ha).sum(); n += hb.size; diff.append(((~hb).mean(), k))
    print(json.dumps(dict(views=len(diff), white_before_pct=round(100 * wb / n, 2), white_after_pct=round(100 * wa / n, 2))))
    if args and args[0].startswith("n="):
        m = int(args[0][2:]); ks = [int(k) for k in np.linspace(N * 0.04, N * 0.96, m)]
    elif args and args[0].startswith("far="):                  # 멀리서 넓게 본 자리 (방 전체가 보이는 그림)
        m = int(args[0][4:]); zs = []
        for k in range(0, N, max(1, N // 300)):
            _, hb, z = before.view(cam["T"][k], cam["K"], (64, 48)); zs.append((float(np.median(z[hb])) if hb.mean() > .5 else 0, k))
        ks = []
        for zm, k in sorted(zs, reverse=True):
            if all(abs(k - k2) > N // (m * 3) for k2 in ks): ks.append(k)
            if len(ks) == m: break
        ks.sort()
    else: ks = [int(a) for a in args]
    fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); rows = []
    for k in ks:
        ph = cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA)
        ib, hb, _ = before.view(cam["T"][k], cam["K"], (W, H)); ia, ha, _ = after.view(cam["T"][k], cam["K"], (W, H))
        print(k, "흰 화소 전 %.1f%% 후 %.1f%%" % (100 * (~hb).mean(), 100 * (~ha).mean()))
        g = np.full((H, 6, 3), 40, np.uint8)
        rows.append(np.hstack([label(ph, f"photo #{k}"), g, label(ib, "before"), g, label(ia, "after")]))
    cv2.imwrite(png, np.vstack(rows)[:, :, ::-1])
