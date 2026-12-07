"""로봇이 지나갈 수 있는 폭 재기: 충돌 메쉬(Collision · Boundary)에서 로봇 높이의 물체를 위에서 내려다본 지도로 만들고, 물체까지의 거리(여유)를 잼.
python free_width.py <작업> <그림> [--h0=0.05] [--h1=1.0] [--half=0.25]
 - half: 로봇 반폭(m). nav2_params.yaml 의 발자국은 길이 0.747 × 폭 0.5 m → 반폭 0.25.
 - 여유 c 마다(0.25 ~ 0.60): 물체에서 c 넘게 떨어진 바닥 넓이 · 그 안에서 물체를 한 바퀴 도는 길이 있는가(가장 큰 덩어리 안에 섬이 있는가).
그림: 빨강 = 물체, 색 = 물체까지의 거리(반폭보다 좁은 곳은 어둡게), 노랑 = 반폭 + 5 cm 로는 지나가지만 반폭 + 15 cm 로는 막히는 병목."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc
from scipy import ndimage as ndi
opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); job, png = [a for a in sys.argv[1:] if not a.startswith("--")][:2]; H0, H1, HALF, CELL = opt("h0", 0.05), opt("h1", 1.0), opt("half", 0.25), 0.02
G = vtc.read_prims(vtc.usd_path(job)); P = []
for k in ("Collision", "Boundary"):
    if k not in G: continue
    v, f = G[k][0].astype(np.float64), G[k][1]; a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]; L = np.maximum(np.linalg.norm(b - a, axis=1), np.linalg.norm(c - a, axis=1)); n = np.clip(np.ceil(L / 0.015).astype(int), 1, 200)
    for kk in np.unique(n):
        m = n == kk; i, j = np.meshgrid(np.arange(kk + 1), np.arange(kk + 1)); ok = i + j <= kk; u, w = (i[ok] / kk)[None, :, None], (j[ok] / kk)[None, :, None]; P.append((a[m][:, None] * (1 - u - w) + b[m][:, None] * u + c[m][:, None] * w).reshape(-1, 3))
P = np.vstack(P); zl = P[np.abs(P[:, 2]) < 0.15, 2]; hh, ee = np.histogram(zl, bins=np.arange(-0.15, 0.151, 0.01)); zf = float(ee[np.argmax(hh)] + 0.005)      # 바닥 높이 = 충돌 메쉬에서 점이 가장 많이 몰린 낮은 높이 (FloorFill 은 바닥보다 5 cm 아래에 깔려 있어 그것으로 재면 바닥이 물체가 된다 — 처음에 그렇게 잘못 쟀다)
x0, y0 = P[:, 0].min() - 0.3, P[:, 1].min() - 0.3; W, Hh = int((P[:, 0].max() + 0.3 - x0) / CELL) + 1, int((P[:, 1].max() + 0.3 - y0) / CELL) + 1; ob = np.zeros((Hh, W), bool); m = (P[:, 2] > zf + H0) & (P[:, 2] < zf + H1); ob[((P[m, 1] - y0) / CELL).astype(int), ((P[m, 0] - x0) / CELL).astype(int)] = True
room = np.zeros((Hh, W), bool); vv = G["Visual"][0]; lowv = vv[np.abs(vv[:, 2] - zf) < 0.08]; room[np.clip(((lowv[:, 1] - y0) / CELL).astype(int), 0, Hh - 1), np.clip(((lowv[:, 0] - x0) / CELL).astype(int), 0, W - 1)] = True; room = ndi.binary_fill_holes(ndi.binary_closing(room, iterations=8))
dist = ndi.distance_transform_edt(~ob) * CELL; dist[~room] = 0; print(f"로봇 높이 {H0} ~ {H1} m 의 물체로 잰 여유 (칸 {CELL * 100:.0f} cm) · 로봇 반폭 {HALF} m")
def comp(c):
    free = dist >= c; lab, k = ndi.label(free)
    if k == 0: return free & False, 0
    big = lab == 1 + int(np.argmax(ndi.sum(free, lab, range(1, k + 1)))); holes = ndi.binary_fill_holes(big) & ~big; hl, hk = ndi.label(holes); loops = sum(1 for q in range(1, hk + 1) if (hl == q).sum() * CELL * CELL > 0.05); return big, loops
LINE = ""
for c in (0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.60):
    big, loops = comp(c)
    if loops: LINE = f"한 바퀴 도는 길이 있는 가장 넓은 통로 폭: {2 * c:.2f} m 까지 (그보다 넓게 잡으면 길이 끊김)"
    print(f"  물체에서 {c:.2f} m 넘게 떨어진 바닥(가장 큰 덩어리) {big.sum() * CELL * CELL:5.1f} m² · 한 바퀴 돌 수 있는 고리 {loops}개  (지나갈 수 있는 통로 폭 ≥ {2 * c:.2f} m)")
a_, _ = comp(HALF + 0.05); b_, _ = comp(HALF + 0.15); neck = a_ & ~ndi.binary_dilation(b_, iterations=int(0.12 / CELL)) & (dist < HALF + 0.15)
im = cv2.applyColorMap(np.clip(dist / 1.0 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_VIRIDIS); im[dist < HALF] = (im[dist < HALF] * 0.35).astype(np.uint8); im[~room] = 255; im[ob] = (40, 40, 220); im[neck] = (0, 230, 255)
big = cv2.resize(im[::-1], None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
from PIL import Image, ImageDraw, ImageFont
pil = Image.fromarray(big[:, :, ::-1]); canvas = Image.new("RGB", (pil.width, pil.height + 150), (20, 20, 20)); canvas.paste(pil, (0, 150)); dr = ImageDraw.Draw(canvas); f1, f2 = ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", 26), ImageFont.truetype("C:/Windows/Fonts/malgun.ttf", 19)
dr.text((12, 8), f"로봇이 지나갈 수 있는 폭 (위에서 본 방 · 로봇 폭 {2 * HALF:.2f} m)", fill=(255, 255, 255), font=f1)
dr.text((12, 48), "빨강 = 충돌 물체(로봇 높이)   어두운 띠 = 물체에 너무 가까워 로봇 몸이 닿는 곳", fill=(255, 220, 120), font=f2)
dr.text((12, 76), "초록 ~ 노랑 = 물체에서 멀수록 밝음(여유 있음)   밝은 노랑 점 = 병목: 폭 0.6 m 로는 지나가지만 0.8 m 로는 막힘", fill=(255, 220, 120), font=f2)
dr.text((12, 106), LINE, fill=(160, 255, 160), font=f2); canvas.save(png); print("그림", png)
