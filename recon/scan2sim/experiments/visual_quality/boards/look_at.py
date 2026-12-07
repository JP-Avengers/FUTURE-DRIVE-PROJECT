"""로봇 눈높이에서 어떤 자리들을 바라본 그림: 전(위) / 후(아래).  python look_at.py <작업> <vt 출력 전> <vt 출력 후> <그림> <result.json 의 목록 이름> [--first=8] [--height=0.35] [--dist=1.0]
자리마다(목록의 center) 둘레 12 방향 가운데, 로봇이 설 수 있고(둘레 0.2 m 가 비어 있음) 거기서 그 자리가 가려지지 않고 보이는 방향을 골라(면의 방향 normal 쪽을 먼저) 그림.
실제 사진에는 이 높이에서 찍은 것이 없어 견줄 수 없다 — 모양이 실제와 맞는지는 cmp_ko.py(실제 사진 | 전 | 후)로 따로 볼 것."""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, vtc, cmpv
opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); job, A, B, png, key = [a for a in sys.argv[1:] if not a.startswith("--")][:5]; N, HT, DIST, W = int(opt("first", 8)), opt("height", 0.35), opt("dist", 1.0), 420; H = W * 3 // 4
r = json.load(open(os.path.join(B, "result.json"), encoding="utf-8")); items = (r[key]["stretches"] if isinstance(r[key], dict) else r[key])[:N]; cam = vtc.cameras(job); G, _, sa = cmpv.scenes(job, A); _, _, sb = cmpv.scenes(job, B); zf = float(np.median(G["FloorFill"][0][:, 2])) if "FloorFill" in G else 0.0
ang = np.arange(12) * np.pi / 6; ring = np.c_[np.cos(ang), np.sin(ang), np.zeros(12)]; up = np.array([0, 0, 1.0]); rows = [[], []]
for it in items:
    c, nn = np.array(it["center"]), np.array(it["normal"]); best = None
    for d in sorted(ring, key=lambda d: -float(d @ nn)):
        o = (np.r_[c[:2], zf + HT] + d * DIST).astype(np.float32); t, _, _ = sb.cast(o, ring.astype(np.float32))
        if np.nanmin(np.where(np.isfinite(t), t, 9.0)) < 0.2: continue
        v = c - o; L = float(np.linalg.norm(v)); t1 = float(sb.cast(o, (v / L)[None].astype(np.float32))[0][0])
        if np.isfinite(t1) and abs(t1 - L) < 0.06: best = o; break
    if best is None: continue
    f = c - best; f /= np.linalg.norm(f); rt = np.cross(f, up); rt /= np.linalg.norm(rt); dn = np.cross(f, rt); P = np.eye(4); P[:3, 0], P[:3, 1], P[:3, 2], P[:3, 3] = rt, dn, f, best
    for j, sc in enumerate((sa, sb)): rows[j].append(cv2.resize(sc.view(P, cam["K"], (W * 2, H * 2))[0], (W, H), interpolation=cv2.INTER_AREA))
if not rows[0]: print("볼 수 있는 자리가 없음"); sys.exit()
n = len(rows[0]); per = 4; out = []
for i in range(0, n, per):
    for j in (0, 1):
        t_ = rows[j][i:i + per] + [np.zeros((H, W, 3), np.uint8)] * (per - len(rows[j][i:i + per])); out.append(np.hstack(t_))
cv2.imwrite(png, np.vstack(out)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88]); print("그림", png, f"(자리 {n}곳 — 줄마다 위가 전, 아래가 후)")
