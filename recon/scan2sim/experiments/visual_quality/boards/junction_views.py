"""벽 ↔ 바닥이 만나는 선 가운데 로봇 눈높이에서 실제로 보이는 구간을 찾아 그 자리를 그림: 무엇이 이상한지 보고 재기 위한 것.
python junction_views.py <작업> <vt 출력> <그림> [--n=8] [--height=0.35] [--dist=0.9] [--at=<자리 json>]
선 위의 점마다(10 cm) 벽에서 dist 만큼 떨어진 로봇 자리가 비어 있고(둘레 0.25 m) 거기서 그 점이 보이면 '보이는 구간'. 그림은 그 자리에서 선을 내려다본 것.
--at 을 주면 자리를 새로 찾지 않고 그 파일의 자리에서 그림(다른 출력과 같은 자리에서 견주기). 자리는 <그림>.json 에 적음."""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
os.environ.setdefault("S2S_LOCAL_PLANES", "2")
import numpy as np, cv2, vtc, vt, cmpv
opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v); job, out, png = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; NP, HT, DIST, W = int(opt("n", 8)), float(opt("height", 0.35)), float(opt("dist", 0.9)), int(opt("w", 520)); H = W * 3 // 4
G, _, sc = cmpv.scenes(job, out); cam = vtc.cameras(job); V, F, C = G["Visual"]; up = np.array([0, 0, 1.0])
if opt("at", ""): spots = json.load(open(opt("at", ""), encoding="utf-8"))["spots"]; tot = None
else:
    c, n, ar = vt.face_data(V, F); planes, th = vt.find_planes(c, n, ar, lambda s: None); fl = [p for p in planes if p["kind"] == "horiz" and p["n"][2] > 0 and abs(p["d"]) < 0.3]; zf = float(max(fl, key=lambda p: p["area"])["d"])
    ang = np.arange(16) * np.pi / 8; dirs = np.c_[np.cos(ang), np.sin(ang), np.zeros(16)].astype(np.float32); spots, tot = [], 0.0
    for p in [p for p in planes if p["kind"] == "wall" and not p.get("local")]:
        nw, dw = np.asarray(p["n"], float), float(p["d"]); ea = np.cross(up, nw); ea /= np.linalg.norm(ea); m = (n @ nw > 0.8) & (np.abs(c @ nw - dw) < 0.04)
        if ar[m].sum() < 1.0: continue
        a = c[m] @ ea
        for x in np.arange(a.min(), a.max(), 0.10):
            pt = ea * x + nw * dw + up * (zf + 0.01); o = (pt + nw * DIST + up * (HT - 0.01)).astype(np.float32); t, _, _ = sc.cast(o, dirs)
            if np.nanmin(np.where(np.isfinite(t), t, 9.0)) < 0.25: continue
            td = float(sc.cast(o, np.array([[0, 0, -1.0]], np.float32))[0][0])
            if not np.isfinite(td) or abs(td - HT) > 0.10: continue      # 발밑에 바닥이 없는 자리(방 밖)는 뺌
            d = pt + nw * 0.03 + up * 0.03 - o; L = float(np.linalg.norm(d)); t1 = float(sc.cast(o, (d / L)[None].astype(np.float32))[0][0])
            if not np.isfinite(t1) or abs(t1 - L) > 0.08: continue
            tot += 0.10; spots.append(dict(o=o.tolist(), pt=pt.tolist(), n=nw.tolist()))
    print(f"로봇 눈높이에서 보이는 벽 ↔ 바닥 선 {tot:.1f} m ({len(spots)} 자리)")
    allspots = spots
    if len(spots) > NP: spots = [spots[i] for i in np.linspace(0, len(spots) - 1, NP).astype(int)]
    json.dump(dict(visible_m=tot, spots=spots, all=allspots), open(png + ".json", "w", encoding="utf-8"))
tiles = []
for i, s in enumerate(spots):
    o, pt = np.array(s["o"]), np.array(s["pt"]); f = pt + up * 0.10 - o; f /= np.linalg.norm(f); r = np.cross(f, up); r /= np.linalg.norm(r); dn = np.cross(f, r); P = np.eye(4); P[:3, 0], P[:3, 1], P[:3, 2], P[:3, 3] = r, dn, f, o
    im = cv2.resize(sc.view(P, cam["K"], (W * 2, H * 2))[0], (W, H), interpolation=cv2.INTER_AREA); cv2.putText(im, str(i + 1), (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2); tiles.append(im)
while len(tiles) % 4: tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite(png, np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)])[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88]); print("그림", png)
