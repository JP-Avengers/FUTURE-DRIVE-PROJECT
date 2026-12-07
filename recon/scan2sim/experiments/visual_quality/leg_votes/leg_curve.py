"""의자 다리를 매끈한 곡선 관 하나로: 깊이로 잡은 다리 자리(depth_legs.py 의 dump)에서 시작해, 여러 사진의 다리 윤곽(양쪽 가장자리)에 맞춰 모양을 고치고, 다리 색은 한 색으로.
python leg_curve.py <작업> <vt 출력(바탕)> <새 출력> <dump 폴더> --chair=6[,..] [--fig=<그림 폴더>]
사용자가 앞 판(depth_legs · leg_refine)을 보고: "색상을 자체 그라데이션 처리하니까 너무 인위적이고 어색하다", "막대기도 곡률도 전혀 다른 3D 모델이다".
 - 앞 판의 모양: 깊이 줄을 2차식으로 맞춤(휜 크롬 다리의 S 자를 못 따라감) → leg_refine 은 점마다 따로 옮겨 톱니가 됨(그림 refine.jpg).
 - 여기서는 다리 하나 = 3차 베지어 곡선 하나(조절점 4개) + 굵기 하나. 생김새가 처음부터 매끈하므로 톱니가 생길 수 없고, 한 번 휘는 S 자 · C 자는 따라감.
   맞추는 것: 사진마다 곡선을 비춰, 곡선 양옆으로 굵기만큼 떨어진 두 줄이 사진의 윤곽(Canny) 위에 오게(윤곽까지 거리 지도 — 튀는 것에 둔감한 손실).
   앞이 막힌 사진(그 사진의 LiDAR 깊이가 곡선보다 5 cm 넘게 앞)은 그 점에서 안 씀. 깊이로 잡은 자리에서 너무 멀어지지 않게(3 cm) 붙잡아 둠.
 - 색: 다리 중심선이 보인 사진(앞이 안 막힌 것)의 화소 가운데 무채색(크롬)인 것의 가운데값 — 다리마다가 아니라 **의자 하나에 한 색**(같은 재질), 높이마다 바꾸지 않음(그라데이션 없음).
 - 맞출 때 안 쓴 사진(홀수 번째)에서 두 줄이 윤곽에서 몇 px 떨어지는지 고치기 전 · 후를 잼.
있던 메쉬는 지우지 않는다. 깊이로 안 잡힌 다리는 지어내지 않는다."""
import sys, os, json, shutil, glob, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views
from scipy.ndimage import map_coordinates
from scipy.optimize import least_squares
from depth_legs import chair_frames
from leg_votes import find_chairs, load_mesh, VW, VH

NS, SIG, PRIOR, CAP = 30, 2.0, 0.03, 25.0          # 곡선 위 점 수 · 윤곽 거리 눈금(px) · 깊이 자리 붙잡기(m) · 거리 지도 상한(px)
R0, RMIN, RMAX = 0.011, 0.007, 0.016               # 굵기(반지름) 처음 값 · 범위 — 회의 의자 크롬 관은 지름 2.2 cm 쯤


def bez(C, t):
    t = t[:, None]; return (1 - t) ** 3 * C[0] + 3 * (1 - t) ** 2 * t * C[1] + 3 * (1 - t) * t ** 2 * C[2] + t ** 3 * C[3]


def bez_d(C, t):
    t = t[:, None]; return 3 * (1 - t) ** 2 * (C[1] - C[0]) + 6 * (1 - t) * t * (C[2] - C[1]) + 3 * t ** 2 * (C[3] - C[2])


def fit_bez(P):
    """줄 점들 → 양 끝을 지나는 3차 베지어(가운데 조절점 둘을 최소제곱)."""
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; t = d / d[-1]; b1, b2 = 3 * (1 - t) ** 2 * t, 3 * (1 - t) * t ** 2
    R = P - np.outer((1 - t) ** 3, P[0]) - np.outer(t ** 3, P[-1]); A = np.c_[b1, b2]; X = np.linalg.lstsq(A, R, rcond=None)[0]; return np.array([P[0], X[0], X[1], P[-1]])


def edge_dt(gray, roi):
    """윤곽(Canny)까지의 거리 지도(px) — roi 안만 계산, 밖은 CAP."""
    x0, y0, x1, y1 = roi; g = cv2.GaussianBlur(gray[y0:y1, x0:x1], (0, 0), 1.2); e = cv2.Canny(g, 25, 70)
    dt = np.full(gray.shape, CAP, np.float32); dt[y0:y1, x0:x1] = np.minimum(cv2.distanceTransform(255 - e, cv2.DIST_L2, 3), CAP); return dt


def sides(VS, i, C, r, t):
    """곡선 점 → 사진 i 의 두 가장자리 화소(2, NS, 2) · 중심 화소 · 깊이."""
    P = bez(C, t); D = bez_d(C, t); u, v, z = views.project(VS, i, P); u2, v2, _ = views.project(VS, i, P + 0.01 * D / np.linalg.norm(D, axis=1, keepdims=True))
    tg = np.c_[u2 - u, v2 - v]; tg /= np.maximum(np.linalg.norm(tg, axis=1, keepdims=True), 1e-9); nr = np.c_[-tg[:, 1], tg[:, 0]]; w = VS["K"][i][0] * r / np.maximum(z, 0.1)
    c = np.c_[u, v]; return np.stack([c + nr * w[:, None], c - nr * w[:, None]]), c, z


def visible(VS, i, C, t, D):
    """곡선 점마다 사진 i 에서 보이나(화면 안 · 앞이 안 막힘)."""
    P = bez(C, t); u, v, z = views.project(VS, i, P); s = D.shape[1] / VW; du, dv = (u * s).astype(int), (v * s).astype(int)
    ok = (z > 0.3) & (u > 5) & (v > 5) & (u < VW - 5) & (v < VH - 5) & (du >= 0) & (dv >= 0) & (du < D.shape[1]) & (dv < D.shape[0])
    ok[ok] &= ~((D[dv[ok], du[ok]] > 0) & (D[dv[ok], du[ok]] < z[ok] - 0.05)); return ok


def fit_leg(VS, C0, frames, dts, depths, t):
    vis = {i: visible(VS, i, C0, t, depths[i]) for i in frames}; fr = [i for i in frames if vis[i].sum() >= 8]
    if len(fr) < 3: return C0, R0, 0
    P0 = bez(C0, t)
    def res(x):
        C = x[:12].reshape(4, 3); r = x[12]; out = []
        for i in fr:
            S, _, _ = sides(VS, i, C, r, t); m = vis[i]
            for k in (0, 1): out.append(map_coordinates(dts[i], [S[k][m, 1], S[k][m, 0]], order=1, mode="constant", cval=CAP) / SIG)
        out.append(((bez(C, t) - P0) / PRIOR).ravel() * np.sqrt(len(fr) / 10)); return np.concatenate(out)
    x0 = np.r_[C0.ravel(), R0]; lo = np.r_[C0.ravel() - 0.06, RMIN]; hi = np.r_[C0.ravel() + 0.06, RMAX]
    sol = least_squares(res, x0, bounds=(lo, hi), loss="soft_l1", f_scale=1.0, diff_step=1e-3, max_nfev=60); return sol.x[:12].reshape(4, 3), float(sol.x[12]), len(fr)


def score(VS, C, r, frames, dts, depths, t):
    d = []
    for i in frames:
        m = visible(VS, i, C, t, depths[i])
        if m.sum() < 8: continue
        S, _, _ = sides(VS, i, C, r, t); d += [map_coordinates(dts[i], [S[k][m, 1], S[k][m, 0]], order=1, mode="constant", cval=CAP) for k in (0, 1)]
    if not d: return np.nan, np.nan
    d = np.concatenate(d); return float(np.median(d)), float((d <= 3).mean())


def tube(line, r, col, ev, ef, ec, base, sides_=12):
    ang = np.arange(sides_) * 2 * np.pi / sides_; rings = []; a_prev = None
    for j in range(len(line)):
        d = line[min(j + 1, len(line) - 1)] - line[max(j - 1, 0)]; d /= max(np.linalg.norm(d), 1e-9)
        a = np.cross(d, [1.0, 0, 0]) if a_prev is None else a_prev - d * (a_prev @ d)                  # 고리가 비틀리지 않게 앞 고리의 방향을 이어 감
        a /= max(np.linalg.norm(a), 1e-9); b = np.cross(d, a); a_prev = a; rings.append(line[j] + np.cos(ang)[:, None] * a * r + np.sin(ang)[:, None] * b * r)
    V = np.vstack(rings); i = np.arange(sides_); jn = (i + 1) % sides_; F = []
    for s in range(len(line) - 1): o = s * sides_; F += [np.c_[o + i, o + jn, o + jn + sides_], np.c_[o + i, o + jn + sides_, o + i + sides_]]
    ev.append(V); ef.append(np.vstack(F) + base); ec.append(np.tile(col, (len(V), 1))); return base + len(V)


if __name__ == "__main__":
    os.environ.pop("S2S_FRAME_SHIFT", None)
    a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out, dump = a[:4]; opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
    want = [int(x) for x in opt("chair", "").split(",") if x]; fig = opt("fig", None); t0 = time.time()
    M = load_mesh(job, src); cam = vtc.cameras(job); VS = views.load(job, cam); chairs = [c for c in find_chairs(M) if not want or c["id"] in want]
    t = np.linspace(0, 1, NS); ev, ef, ec, base, made = [], [], [], 0, []
    for ch in chairs:
        p = os.path.join(dump, f"chair{ch['id']}", "depth_legs.npz")
        if not os.path.exists(p): print(f"  의자 #{ch['id']}: depth_legs 결과 없음 — 건너뜀"); continue
        L = np.load(p)["lines"]; legs = [L[L[:, 3] == j, :3] for j in np.unique(L[:, 3])]; legs = [q for q in legs if len(q) >= 5]
        allf = sorted(i for pp in chair_frames(VS, ch) for i in pp); fr = allf[:: max(len(allf) // 90, 1)]
        imgs = vtc.read_frames_exact(VS["video"], [i + views.VSHIFT for i in fr]); fr = [i for i in fr if i + views.VSHIFT in imgs]; fit_f, test_f = fr[0::2], fr[1::2]
        lo, hi = np.array(ch["box_min"]) - 0.1, np.array(ch["box_max"]) + 0.1; box = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]); dts, depths, grays = {}, {}, {}
        for i in fr:
            u, v, z = views.project(VS, i, box)
            if (z < 0.2).any(): continue
            roi = (int(max(u.min(), 0)), int(max(v.min(), 0)), int(min(u.max(), VW)), int(min(v.max(), VH)))
            if roi[2] - roi[0] < 40 or roi[3] - roi[1] < 40: continue
            g = cv2.cvtColor(imgs[i + views.VSHIFT], cv2.COLOR_RGB2GRAY); dts[i] = edge_dt(g, roi); depths[i] = vtc.read_depth(VS["depth"].format(i))
        fit_f, test_f = [i for i in fit_f if i in dts], [i for i in test_f if i in dts]; res_legs, cols = [], []
        for k, P in enumerate(legs):
            C0 = fit_bez(P); before = score(VS, C0, R0, test_f, dts, depths, t); C, r, nf = fit_leg(VS, C0, fit_f, dts, depths, t)
            C, r, nf = fit_leg(VS, C, fit_f, dts, depths, t) if nf else (C, r, nf)              # 고친 자리에서 보이는 점을 다시 가려 한 번 더
            after = score(VS, C, r, test_f, dts, depths, t); line = bez(C, np.linspace(0, 1, 40)); mv = np.linalg.norm(bez(C, t) - bez(C0, t), axis=1)
            if not (after[0] <= before[0] + 0.5): C, r, line, after = C0, R0, bez(C0, np.linspace(0, 1, 40)), before   # 안 쓴 사진에서 나빠지면 깊이 곡선 그대로
            for i in fit_f:                                                                      # 색: 중심선이 보인 사진의 화소
                m = visible(VS, i, C, t, depths[i]); _, c2, _ = sides(VS, i, C, r, t)
                for (uu, vv) in c2[m]: cols.append(imgs[i + views.VSHIFT][int(vv), int(uu)])
            res_legs.append((line, r)); made.append(dict(chair=ch["id"], leg=k, center=np.round(line.mean(0), 3).tolist(), normal=[1.0, 0.0, 0.0], radius_cm=round(100 * r, 2), frames=nf,
                                                        test_edge_px_before=round(before[0], 1), test_edge_px_after=round(after[0], 1), test_within3px_before=round(before[1], 2), test_within3px_after=round(after[1], 2), moved_cm_median=round(100 * float(np.median(mv)), 1)))
            print(f"  의자 #{ch['id']} 다리 {k}: 사진 {nf}장 · 굵기 {200 * r:.1f} cm · 안 쓴 사진에서 윤곽까지 {before[0]:.1f} → {after[0]:.1f} px (3 px 안 {before[1]:.2f} → {after[1]:.2f}) · 옮김 {100 * np.median(mv):.1f} cm")
        cc = np.array(cols, float) if cols else np.zeros((0, 3)); lum = cc.mean(1) if len(cc) else np.zeros(0); grey = cc[((cc.max(1) - cc.min(1)) < 18) & (lum > 60) & (lum < 200)] if len(cc) else cc     # 크롬은 무채색 — 노란 바닥 · 갈색 책상이 비친 화소(중심선이 1 ~ 2 px 빗나간 것)는 뺌(처음에 다 섞었더니 갈색 0.50, 0.49, 0.43). 아주 어두운 것(바퀴 · 그늘)과 아주 밝은 것(흰 바닥 · 벽)도 뺌(넣으면 0.43 으로 실제보다 어두웠다)
        col = np.median(grey if len(grey) >= 30 else cc, 0) / 255.0 if len(cc) else np.array([0.6, 0.6, 0.6]); print(f"  색 표본 {len(cc)} 가운데 무채색 {len(grey)}")
        print(f"  의자 #{ch['id']} 다리 색(한 색): {np.round(col, 3).tolist()}")
        for line, r in res_legs: base = tube(line, r, col, ev, ef, ec, base)
        for m_ in made:
            if m_["chair"] == ch["id"]: m_["color"] = np.round(col, 3).tolist()
        if fig: os.makedirs(fig, exist_ok=True); np.savez(os.path.join(fig, f"chair{ch['id']}_curve.npz"), lines=np.vstack([np.c_[l, np.full(len(l), j)] for j, (l, _) in enumerate(res_legs)]), test=np.array(test_f))
    print(f"다리 {len(made)}개 · {time.time() - t0:.0f}초")
    if "--dry" in sys.argv: sys.exit()
    if os.path.isdir(out): shutil.rmtree(out)
    shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
    if ev: np.savez(os.path.join(out, f"extra_{len(glob.glob(os.path.join(out, 'extra_*.npz'))):03d}.npz"), v=np.vstack(ev).astype(np.float32), f=np.vstack(ef).astype(np.int64), c=np.clip(np.vstack(ec), 0, 1).astype(np.float32))
    res["leg_curve"] = made; json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
