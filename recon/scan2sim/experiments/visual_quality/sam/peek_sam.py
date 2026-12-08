"""살펴보기: '빠진 곳 찾기'가 잡은 3D 자리를 사진에 비춰 SAM 점 힌트로 주고, 마스크 3장(작은 것 ~ 큰 것)을 사진 위에.
python peek_sam.py <작업> <missing_pts.npy> <출력.jpg> <x0,y0,x1,y1(방 좌표 m — 볼 자리)> <영상 줄,...> [--thin]
--thin: 힌트를 3D 자리 대신 그 사진의 LiDAR 에서 바로 — 볼 자리(바닥 위 3 ~ 60 cm 상자) 안의 "양옆이 뚫린 가는 화소". 3D 자리로 주면 옆 모니터 테두리에 찍혔다."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "leg_votes")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views, sam_common as SC
from PIL import Image, ImageDraw, ImageFont
os.environ.pop("S2S_FRAME_SHIFT", None)
job, mp, out, box, rows = sys.argv[1], sys.argv[2], sys.argv[3], [float(x) for x in sys.argv[4].split(",")], [int(x) for x in sys.argv[5].split(",")]
cam = vtc.cameras(job); VS = views.load(job, cam); P = np.load(mp); P = P[(P[:, 0] > box[0]) & (P[:, 0] < box[2]) & (P[:, 1] > box[1]) & (P[:, 1] < box[3])]
zf = float(np.percentile(vtc.read_prims(vtc.usd_path(job))["Visual"][0][:, 2], 1)); cxy = P[:, :2].mean(0); ang = np.linspace(0, 2 * np.pi, 12, endpoint=False); ring = np.c_[cxy[0] + 0.45 * np.cos(ang), cxy[1] + 0.45 * np.sin(ang), np.full(12, zf + 0.005)]
S = SC.Sam("GPU"); fr = vtc.read_frames_exact(VS["video"], [r + views.VSHIFT for r in rows]); F = ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", 22); tiles = []
for r in rows:
    rgb = fr[r + views.VSHIFT]; D = vtc.read_depth(VS["depth"].format(r)); sx = D.shape[1] / 1920
    u, v, z = views.project(VS, r, P); ok = (z > 0.2) & (u > 5) & (v > 5) & (u < 1915) & (v < 1435); du, dv = (u[ok] * sx).astype(int), (v[ok] * sx).astype(int); dd = D[np.clip(dv, 0, D.shape[0] - 1), np.clip(du, 0, D.shape[1] - 1)]
    vis = np.flatnonzero(ok)[(dd <= 0) | (z[ok] < dd + 0.05)]                                       # 앞이 안 막힌 점만
    if "--thin" in sys.argv:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "missing")); from thin_px import thin_mask
        cf = cv2.imread(VS["conf"].format(r), cv2.IMREAD_UNCHANGED); Dv = np.where(cf >= 2, D, 0).astype(np.float32); tm = thin_mask(Dv, 6)
        jj, ii = np.nonzero(tm); zz = Dv[jj, ii]; fx, fy, cx, cy = VS["K"][r] * sx; T = VS["T"][r]; Q = np.c_[(ii - cx) * zz / fx, (jj - cy) * zz / fy, zz] @ T[:3, :3].T + T[:3, 3]
        inb = (Q[:, 0] > box[0]) & (Q[:, 0] < box[2]) & (Q[:, 1] > box[1]) & (Q[:, 1] < box[3]) & (Q[:, 2] > zf + 0.03) & (Q[:, 2] < zf + 0.6)
        if inb.sum() < 3: continue
        cand = np.c_[ii[inb], jj[inb]] / sx; pos = [cand[0]]
        for _ in range(min(7, len(cand)) - 1): d_ = np.min(np.linalg.norm(cand[:, None] - np.array(pos)[None], axis=2), 1); pos.append(cand[int(np.argmax(d_))])      # 서로 멀리 떨어진 점(가장 먼 점 고르기)
        pos = np.array(pos)
    else:
        if len(vis) < 3: continue
        pos = np.c_[u[vis], v[vis]]; o = np.argsort(z[vis]); pos = pos[o][np.linspace(0, len(o) - 1, min(6, len(o))).astype(int)]
    nu, nv, nz = views.project(VS, r, ring); neg = np.c_[nu, nv][(nz > 0.2) & (nu > 5) & (nv > 5) & (nu < 1915) & (nv < 1435)][:4]
    E = S.embed(rgb); M, sc = S.masks(E, np.vstack([pos, neg]), np.r_[np.ones(len(pos)), np.zeros(len(neg))])
    ys, xs = np.nonzero(M.any(0)); x0, x1, y0, y1 = max(xs.min() - 120, 0), min(xs.max() + 120, 1920), max(ys.min() - 120, 0), min(ys.max() + 120, 1440); row = [rgb.copy()]
    for k in range(3):
        o_ = rgb.copy(); o_[M[k]] = (0.45 * o_[M[k]] + 0.55 * np.array([255, 0, 255])).astype(np.uint8)
        for p_ in pos: cv2.circle(o_, (int(p_[0]), int(p_[1])), 9, (0, 255, 0), -1)
        for p_ in neg: cv2.circle(o_, (int(p_[0]), int(p_[1])), 9, (255, 0, 0), -1)
        row.append(o_)
    t = np.hstack([cv2.resize(q[y0:y1, x0:x1], None, fx=360 / (y1 - y0), fy=360 / (y1 - y0)) for q in row]); p = Image.fromarray(t); d = ImageDraw.Draw(p); cw = t.shape[1] // 4
    d.text((6, 4), f"줄 {r}", font=F, fill=(255, 255, 0))
    for k in range(3): d.text((cw * (k + 1) + 6, 4), f"마스크 {k + 1} · 점수 {sc[k]:.2f}", font=F, fill=(255, 255, 0))
    tiles.append(np.asarray(p))
W = max(t.shape[1] for t in tiles); tiles = [np.hstack([t, np.full((t.shape[0], W - t.shape[1], 3), 255, np.uint8)]) for t in tiles]; hd = Image.new("RGB", (W, 36), (20, 20, 20))
ImageDraw.Draw(hd).text((8, 6), "SAM: 실제 사진 | 마스크 1 · 2 · 3 (작은 것 ~ 큰 것) · 초록 점 = 이것(빠진 곳으로 잡힌 3D 자리) · 빨강 점 = 아님(둘레 바닥)", font=F, fill=(255, 255, 255))
Image.fromarray(np.vstack([np.asarray(hd)] + tiles)).save(out, quality=88); print(out)
