"""로봇 눈높이(바닥에서 height m)에서 둘러본 그림: 촬영자가 지나간 자리 n 곳에서 앞 · 왼쪽 · 뒤 · 오른쪽을 봄.  python robot_views.py <작업> <vt 출력> <그림> [--n=4] [--height=0.35] [--w=420]
사용자: "로봇 시점(낮은 눈높이)에서 봤을 때 일그러짐 · 잘못된 텍스쳐 · 계단 · 톱니가 없어야 한다" — 키프레임 자리(사람 눈높이)에서만 보면 이런 흠이 안 보인다."""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, cmpv
opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); job, out, png = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; NP, HT, W = int(opt("n", 4)), opt("height", 0.35), int(opt("w", 420)); H = W * 3 // 4
G, _, sc = cmpv.scenes(job, out); cam = vtc.cameras(job); T = cam["T"]; zf = float(np.median(G["FloorFill"][0][:, 2])) if "FloorFill" in G else float(np.percentile(G["Visual"][0][:, 2], 2)); rows = []
# 로봇이 설 수 있는 자리만: 그 높이에서 사방 16방향으로 0.45 m 안에 아무것도 없는 키프레임 자리 (촬영자가 가구 위로 손을 뻗어 지나간 자리는 가구 속이 됨 — 처음에 그런 자리에서 본 그림으로 잘못 판단했다)
ang = np.arange(16) * np.pi / 8; dirs = np.c_[np.cos(ang), np.sin(ang), np.zeros(16)].astype(np.float32); free = []
for k in range(0, len(T), 5):
    o = np.array([T[k][0, 3], T[k][1, 3], zf + HT], np.float32); t, _, _ = sc.cast(o, dirs); free.append((float(np.nanmin(np.where(np.isfinite(t), t, 9.0))), k))
ok = [k for d_, k in free if d_ > 0.45]; pick = [ok[i] for i in np.linspace(0, len(ok) - 1, NP).astype(int)] if ok else []
for k in pick:
    f0 = T[k][:3, 2] * [1, 1, 0]; f0 /= np.linalg.norm(f0) + 1e-9; tiles = []
    for q in range(4):
        a = np.pi / 2 * q; f = np.array([f0[0] * np.cos(a) - f0[1] * np.sin(a), f0[0] * np.sin(a) + f0[1] * np.cos(a), 0.0]); r = np.array([f[1], -f[0], 0.0]); P = np.eye(4); P[:3, 0], P[:3, 1], P[:3, 2] = r, [0, 0, -1.0], f; P[:3, 3] = [T[k][0, 3], T[k][1, 3], zf + HT]
        im = cv2.resize(sc.view(P, cam["K"], (W * 2, H * 2))[0], (W, H), interpolation=cv2.INTER_AREA); cv2.putText(im, f"kf{k} {['front', 'left', 'back', 'right'][q]}", (5, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1); tiles.append(im)
    rows.append(np.hstack(tiles))
cv2.imwrite(png, np.vstack(rows)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85]); print("그림", png)
