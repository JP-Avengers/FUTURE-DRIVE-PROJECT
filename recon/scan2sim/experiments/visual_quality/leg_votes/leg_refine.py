"""깊이로 잡은 다리 자리(depth_legs.py)를 사진 윤곽에 맞춰 모양을 고침 — 사용자: "막대기도 곡률도 전혀 다른 3D 모델", "그라데이션은 인위적".
python leg_refine.py <작업> <vt 출력> <dump> <의자 번호> [--out=<그림 폴더>]
1) 다리 줄의 1 cm 마다, 사진에서 그 점의 줄 방향에 수직으로 ±3 cm 만 훑어(전체가 아니라 둘레만) 반대 방향 윤곽 두 개(막대의 양쪽 가장자리)를 찾음 → 막대 가운데.
2) 여러 사진의 막대 가운데에 맞게 다리 점들을 옮김(최소제곱 · 튀는 것에 둔감 · 굽힘 부드럽게 · 깊이 자리에서 너무 멀어지지 않게). 2차식이 아니라 점마다 움직여 꺾임을 따라감.
3) 맞출 때 안 쓴 사진(짝수 · 홀수로 나눔)에서 윤곽과 몇 px 어긋나는지 고치기 전 · 후를 잼."""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views
from scipy.ndimage import map_coordinates
from scipy.optimize import least_squares
from depth_legs import chair_frames
from leg_votes import find_chairs, load_mesh, VW, VH

WIDTH = 0.022                  # 회의 의자 다리 굵기(사진에서 본 크롬 관, 대략) — 찾을 때 폭 0.5 ~ 1.6 배까지 허용
SEARCH = 0.03                  # 둘레 ±3 cm 만 훑음
GMIN = 3.0                     # 윤곽 세기(흐린 회색 값의 화소당 변화) 아래면 윤곽 아님


def resample(line, step=0.01):
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(line, axis=0), axis=1))]; s = np.arange(0, d[-1] + 1e-9, step)
    return np.stack([np.interp(s, d, line[:, c]) for c in range(3)], 1)


def detect(gray, VS, i, P, D):
    """다리 점들 P(N,3) 를 사진 i 에 비춰, 점마다 줄 수직 방향으로 ±SEARCH 훑어 막대 가운데까지의 거리(px, 법선 방향) · 세기 · 2D 자리 · 법선. 못 찾으면 nan."""
    N = len(P); u, v, z = views.project(VS, i, P); fx = VS["K"][i][0]; off = np.full(N, np.nan); conf = np.zeros(N); nrm = np.zeros((N, 2))
    t = np.gradient(np.c_[u, v], axis=0); t = t / np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-6); nrm = np.c_[-t[:, 1], t[:, 0]]
    s = D.shape[1] / VW
    for j in range(N):
        if not (z[j] > 0.3 and 20 < u[j] < VW - 20 and 20 < v[j] < VH - 20): continue
        du, dv = int(u[j] * s), int(v[j] * s)
        if 0 <= du < D.shape[1] and 0 <= dv < D.shape[0] and 0 < D[dv, du] < z[j] - 0.05: continue          # 앞이 막힘
        R = fx * SEARCH / z[j]; w = fx * WIDTH / z[j]; ss = np.arange(-R - w, R + w + 1e-6, 0.5)
        prof = map_coordinates(gray, [v[j] + ss * nrm[j, 1], u[j] + ss * nrm[j, 0]], order=1, mode="nearest"); g = np.gradient(prof, 0.5)
        pk = [k for k in range(1, len(g) - 1) if abs(g[k]) >= GMIN and abs(g[k]) >= abs(g[k - 1]) and abs(g[k]) >= abs(g[k + 1])]
        best = None
        for a in range(len(pk)):
            for b in range(a + 1, len(pk)):
                ka, kb = pk[a], pk[b]; sep = ss[kb] - ss[ka]
                if g[ka] * g[kb] >= 0 or not (0.5 * w <= sep <= 1.6 * w): continue
                c = (ss[ka] + ss[kb]) / 2
                if abs(c) > R: continue
                sc = min(abs(g[ka]), abs(g[kb])) * (1 - 0.5 * abs(c) / R)
                if best is None or sc > best[0]: best = (sc, c)
        if best: off[j], conf[j] = best[1], best[0]
    return off, conf, np.c_[u, v], nrm


BEND = float(next((x[7:] for x in sys.argv if x.startswith("--bend=")), 0.0003))   # 1 cm 마다 2차 차분의 눈금(m): 반지름 20 cm 휨 = 0.5 mm. 2 mm 로 두었더니 점마다 톱니처럼 꺾였다(그림 refine.jpg)


def refine(VS, P0, obs, lam=1.0, prior=0.02, sig=2.0):
    """obs: [(i, j, 2D 목표 점, 법선, 세기)] → 다리 점들을 옮김. 남은 값 = 법선 방향 어긋남(px)/sig(튀는 것에 둔감) + 굽힘(2차 차분)/BEND × lam + 깊이 자리에서 벗어남/prior."""
    N = len(P0); fr = sorted(set(o[0] for o in obs)); byf = {f: [o for o in obs if o[0] == f] for f in fr}
    def res(x):
        P = x.reshape(N, 3); r = []
        for f in fr:
            J = np.array([o[1] for o in byf[f]]); u, v, z = views.project(VS, f, P[J]); tg = np.array([o[2] for o in byf[f]]); nn = np.array([o[3] for o in byf[f]])
            r.append(((np.c_[u, v] - tg) * nn).sum(1) / sig)
        r.append(lam * (P[:-2] - 2 * P[1:-1] + P[2:]).ravel() / BEND * np.sqrt(len(obs) / max(N, 1) / 10)); r.append(((P - P0) / prior).ravel()); return np.concatenate(r)
    sol = least_squares(res, P0.ravel(), loss="soft_l1", f_scale=1.0, max_nfev=200); return sol.x.reshape(N, 3)


def score(VS, frames, grays, depths, P):
    """맞출 때 안 쓴 사진들에서: 윤곽이 잡힌 점의 비율, 잡힌 점의 어긋남(px) 가운데값."""
    offs, n = [], 0
    for i in frames:
        off, conf, _, _ = detect(grays[i], VS, i, P, depths[i]); m = np.isfinite(off); n += len(off); offs += list(np.abs(off[m]))
    return (len(offs) / max(n, 1), float(np.median(offs)) if offs else np.nan)


if __name__ == "__main__":
    os.environ.pop("S2S_FRAME_SHIFT", None)
    a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, dump, cid = a[:4]; cid = int(cid)
    outd = next((x[6:] for x in sys.argv if x.startswith("--out=")), os.path.join(dump, f"chair{cid}"))
    M = load_mesh(job, src); ch = [c for c in find_chairs(M) if c["id"] == cid][0]; cam = vtc.cameras(job); VS = views.load(job, cam)
    L = np.load(os.path.join(dump, f"chair{cid}", "depth_legs.npz"))["lines"]; legs = [resample(L[L[:, 3] == j, :3]) for j in np.unique(L[:, 3])]
    allf = sorted(i for p in chair_frames(VS, ch) for i in p); fr = allf[:: max(len(allf) // 80, 1)]; fit_f, test_f = fr[0::2], fr[1::2]
    imgs = vtc.read_frames_exact(VS["video"], [i + views.VSHIFT for i in fr]); fr = [i for i in fr if i + views.VSHIFT in imgs]; fit_f = [i for i in fit_f if i in fr]; test_f = [i for i in test_f if i in fr]
    grays = {i: cv2.GaussianBlur(cv2.cvtColor(imgs[i + views.VSHIFT], cv2.COLOR_RGB2GRAY).astype(np.float32), (0, 0), 1.5) for i in fr}; depths = {i: vtc.read_depth(VS["depth"].format(i)) for i in fr}
    out = []
    for k, P0 in enumerate(legs):
        P = P0.copy(); before = score(VS, test_f, grays, depths, P0)
        for it in range(3):                                                             # 찾기 → 옮기기를 세 번(옮긴 자리 둘레에서 다시 찾음)
            obs = []
            for i in fit_f:
                off, conf, uv, nrm = detect(grays[i], VS, i, P, depths[i])
                for j in np.flatnonzero(np.isfinite(off)): obs.append((i, j, uv[j] + off[j] * nrm[j], nrm[j], conf[j]))
            if len(obs) < 10: break
            P = refine(VS, P0, obs)
        after = score(VS, test_f, grays, depths, P); mv = np.linalg.norm(P - P0, axis=1)
        out.append(dict(leg=k, points=len(P0), obs=len(obs), before_found=round(before[0], 2), before_px=round(before[1], 1), after_found=round(after[0], 2), after_px=round(after[1], 1), moved_cm_median=round(100 * float(np.median(mv)), 1), moved_cm_max=round(100 * float(mv.max()), 1)))
        print(f"  다리 {k}: 점 {len(P0)} · 맞춤에 쓴 윤곽 {len(obs)} · 안 쓴 사진에서 — 윤곽 잡힘 {before[0]:.2f} → {after[0]:.2f}, 어긋남 {before[1]:.1f} → {after[1]:.1f} px · 옮긴 거리 가운데 {100 * np.median(mv):.1f} cm (최대 {100 * mv.max():.1f})")
        legs[k] = P
    np.savez(os.path.join(outd, "refined.npz"), lines=np.vstack([np.c_[P, np.full(len(P), k)] for k, P in enumerate(legs)]), test=np.array(test_f), fit=np.array(fit_f))
    json.dump(out, open(os.path.join(outd, "refine.json"), "w"), indent=1)
