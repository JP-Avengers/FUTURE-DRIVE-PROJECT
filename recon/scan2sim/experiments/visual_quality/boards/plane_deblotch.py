"""판(천장 · 벽) 텍스처의 얼룩 지우기 — 모양 · uv 는 그대로, 그림만.
python plane_deblotch.py <작업> <vt 출력(바탕)> <새 출력> [--floor] [--sheets=13,0,...] [--keep=0] [--lo=0.03] [--hi=0.8] [--tau=0.2]
사용자: "지금 의자가 문제가 아니라 얼룩덜룩이 문제인데" → A "판 얼룩 지우기".
생각: 천장 · 흰 벽은 실제로 거의 한 색이다. 텍스처를 세 크기로 나눔(로그 빛, 채널마다):
  잔무늬(--lo 보다 작음: 타일 줄 · 점)  → 그대로
  얼룩(--lo ~ --hi)                    → 지움(--keep 만큼 남김, 기본 0)
  넓은 흐름(--hi 보다 큼: 방 전체 밝기) → 그대로
바탕과 크게 다른 것(조명 패널 · 화이트보드 · 문 · 콘센트)은 '넓은 흐름'을 정할 때 무게를 줄이고(코시 무게, --tau) 그 자리는 고치지 않는다.
같은 벽이 판 여러 개로 나뉜 곳(법선 · 거리 8 cm 안)은 넓은 흐름을 한 격자에서 함께 구한다(따로 하면 판 경계가 보였다 — plane_mosaic 벽).
"""
import sys, os, json, shutil, time, glob
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc
a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, src, out = a[:3]
opt = lambda k, d: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), d)
LO, HI, TAU, KEEP = float(opt("lo", 0.03)), float(opt("hi", 0.8)), float(opt("tau", 0.2)), float(opt("keep", 0))
CELL = 0.02; t0 = time.time()
lin = lambda x: vtc.srgb2lin(np.clip(x, 0, 1)).astype(np.float32)
srgb = lambda x: np.clip(vtc.lin2srgb(np.clip(x, 0, None)), 0, 1).astype(np.float32)

def affine(V, F, UV):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); ar = np.linalg.norm(fn, axis=1); n0 = fn[np.argmax(ar)] / max(ar.max(), 1e-12)
    if n0[np.argmax(np.abs(n0))] < 0: n0 = -n0
    e1 = np.cross(n0, [0, 0, 1.0]) if abs(n0[2]) < 0.9 else np.cross(n0, [1.0, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n0, e1)
    X2 = np.c_[V @ e1, V @ e2]; A_ = np.c_[X2, np.ones(len(V))]; M = np.linalg.lstsq(A_, UV, rcond=None)[0]
    ok = np.abs(A_ @ M - UV).max() < 0.005 and np.all(np.abs(V @ n0 - np.median(V @ n0)) < 0.01)
    return dict(n=n0, e1=e1, e2=e2, d=float(np.median(V @ n0)), M=M, area=float(ar.sum() / 2)) if ok else None

def ncg(x, w, s):                                                                                    # 무게 준 가우스 평균(무게 합도 돌려줌)
    if s <= 0.3: return x, w
    num = cv2.GaussianBlur(x * w[..., None] if x.ndim == 3 else x * w, (0, 0), s); den = cv2.GaussianBlur(w, (0, 0), s)
    return num / np.maximum(den, 1e-6)[..., None] if x.ndim == 3 else num / np.maximum(den, 1e-6), den

if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(src, out); res = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
# 1) 판 고르기: 천장 · 벽(--floor 면 바닥도). 평면 · 1차 uv 인 판만
want = [int(x) for x in opt("sheets", "").split(",") if x]; S = {}
for p in sorted(glob.glob(os.path.join(src, "sheet_*.npz"))):
    k = int(os.path.basename(p)[6:9]); d = np.load(p)
    if want and k not in want: continue
    af = affine(d["v"].astype(np.float64), d["f"], d["uv"].astype(np.float64))
    if af is None: continue
    kind = "벽" if abs(af["n"][2]) < 0.3 else ("천장" if af["d"] > 1.5 else ("바닥" if af["d"] < 0.3 else "기타"))
    if kind == "기타" or (kind == "바닥" and "--floor" not in sys.argv and not want): continue
    S[k] = dict(af, kind=kind, uv=d["uv"].astype(np.float64), f=d["f"])
# 2) 거의 같은 평면끼리 묶기
groups, used = [], set()
for k in sorted(S, key=lambda k: -S[k]["area"]):
    if k in used: continue
    g = [r for r in S if r not in used and abs(S[r]["n"] @ S[k]["n"]) > 0.995 and abs(S[r]["d"] * np.sign(S[r]["n"] @ S[k]["n"]) - S[k]["d"]) < 0.08]
    used.update(g); groups.append(g)
stats = []
for g in groups:
    t1 = time.time(); b = S[g[0]]; e1, e2 = b["e1"], b["e2"]; parts = []
    for k in g:                                                                                      # 판마다: 텍스처(선형) · 2 cm 칸 그림 · 칸 중심의 묶음 평면 좌표
        s_ = S[k]; img = cv2.imread(os.path.join(src, f"sheet_{k:03d}.jpg"))[:, :, ::-1]; th, tw = img.shape[:2]
        Mi = np.linalg.inv(s_["M"][:2]); ts = float(np.linalg.norm(Mi[0]) / tw); sc = max(1, int(round(CELL / ts)))
        cov = np.zeros((th, tw), np.uint8); cv2.fillPoly(cov, list(np.round(np.c_[s_["uv"][:, 0] * tw, (1 - s_["uv"][:, 1]) * th] * 16).astype(np.int32)[s_["f"]]), 1, shift=4); cov = cov > 0
        L = lin(img.astype(np.float32) / 255); lg = np.log(L + 2e-3)
        Y = L @ np.float32([0.2126, 0.7152, 0.0722]); M0 = (cov & (L.max(2) < 0.95) & (Y > 0.01)).astype(np.float32)
        h4, w4 = -(-th // sc), -(-tw // sc); lg4 = cv2.resize(lg * M0[..., None], (w4, h4), interpolation=cv2.INTER_AREA); m4 = cv2.resize(M0, (w4, h4), interpolation=cv2.INTER_AREA)
        lg4 = lg4 / np.maximum(m4, 1e-6)[..., None]; m4 = (m4 > 0.5).astype(np.float32)
        yy, xx = np.mgrid[0:h4, 0:w4]; px = (xx.ravel() + 0.5) * sc; py = (yy.ravel() + 0.5) * sc
        x2 = (np.c_[px / tw, 1 - py / th] - s_["M"][2]) @ Mi; X = x2[:, :1] * s_["e1"] + x2[:, 1:] * s_["e2"] + s_["d"] * s_["n"]
        parts.append(dict(k=k, img=img, cov=cov, L=L, lg=lg, M0=M0, lg4=lg4, m4=m4, P=np.c_[X @ e1, X @ e2].reshape(h4, w4, 2), sc=sc, ts=ts))
    allP = np.vstack([p["P"].reshape(-1, 2) for p in parts]); o = allP.min(0) - 2 * HI; GW, GH = (np.ceil((allP.max(0) + 2 * HI - o) / CELL).astype(int) + 1)
    if GW * GH > 6e6: print(f"묶음 {g}: 너무 큼 — 건너뜀", flush=True); continue
    for p in parts: gi = ((p["P"] - o) / CELL); p["gx"], p["gy"] = gi[..., 0].astype(np.float32), gi[..., 1].astype(np.float32)
    # 3) 넓은 흐름: 묶음 격자에서 무게 준 가우스(σ = --hi), 바탕과 다른 칸은 코시 무게로 줄이며 3번
    for p in parts: p["w"] = p["m4"].copy()
    for it in range(3):
        num = np.zeros((GH, GW, 3), np.float32); den = np.zeros((GH, GW), np.float32)
        for p in parts:
            ix, iy = np.clip(np.round(p["gx"]).astype(int), 0, GW - 1).ravel(), np.clip(np.round(p["gy"]).astype(int), 0, GH - 1).ravel(); w_ = p["w"].ravel()
            np.add.at(den, (iy, ix), w_);
            for c in range(3): np.add.at(num[..., c], (iy, ix), p["lg4"][..., c].ravel() * w_)
        Bg = cv2.GaussianBlur(num, (0, 0), HI / CELL) / np.maximum(cv2.GaussianBlur(den, (0, 0), HI / CELL), 1e-6)[..., None]
        for p in parts:
            p["B4"] = cv2.remap(Bg, p["gx"], p["gy"], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE); r = (p["lg4"] - p["B4"]) @ np.float32([0.2126, 0.7152, 0.0722])
            p["w"] = p["m4"] / (1 + (r / TAU) ** 2)
    # 4) 판마다 얼룩 = (--lo 로 흐린 것) − 넓은 흐름, 바탕과 다른 칸은 무게가 작아 거의 안 고침 → 전체 해상도로 늘려 뺌
    for p in parts:
        r4 = p["lg4"] - p["B4"]; c4, ws = ncg(r4, p["w"], LO / CELL); c4 = c4 * np.clip(ws / 0.3, 0, 1)[..., None]
        c4 = np.clip(c4 * (1 - KEEP), -0.4, 0.4).astype(np.float32); th, tw = p["cov"].shape
        cf = cv2.resize(c4, (tw, th), interpolation=cv2.INTER_LINEAR)
        new = srgb(p["L"] * np.exp(-cf) * p["cov"][..., None] + p["L"] * (~p["cov"])[..., None])
        cv2.imwrite(os.path.join(out, f"sheet_{p['k']:03d}.jpg"), (new[:, :, ::-1] * 255 + 0.5).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 94])
        y4 = np.abs(c4 @ np.float32([0.2126, 0.7152, 0.0722]))[p["m4"] > 0]
        stats.append(dict(sheet=p["k"], kind=S[p["k"]]["kind"], group=g, fix_median=round(float(np.median(y4)) if len(y4) else 0, 3), fix_p90=round(float(np.percentile(y4, 90)) if len(y4) else 0, 3), untouched=round(float((p["w"][p["m4"] > 0] < 0.3).mean()) if (p["m4"] > 0).any() else 0, 3)))
    print(f"묶음 {[S[k]['kind'] for k in g[:1]][0]} {g}: 고친 정도(밝기, 로그) 가운데 {np.median([s['fix_median'] for s in stats[-len(parts):]]):.3f} · 바탕과 달라 거의 안 고친 칸 {np.mean([s['untouched'] for s in stats[-len(parts):]]):.2f} ({time.time() - t1:.0f}초)", flush=True)
res["plane_deblotch"] = dict(lo=LO, hi=HI, tau=TAU, keep=KEEP, sheets=stats); json.dump(res, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
print(f"끝 · 판 {len(stats)}개 · {time.time() - t0:.0f}초", flush=True)
