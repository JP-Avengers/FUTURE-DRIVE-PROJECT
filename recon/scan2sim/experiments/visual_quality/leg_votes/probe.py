"""재기: 메쉬에 남은 다리 토막 자리(좌석 밑 8 cm ~ 바닥 위 8 cm 의 면 = 거의 다리)에서 사진마다 '막대 위'인 비율 vs 범위 안 아무 칸.
다리 자리가 확실히 높아야 투표가 다리를 가려낼 수 있다. 여유 화소(tol)별로 잼 — 자세 · 시간 어긋남이 얼마인지도 알 수 있음.
python probe.py <작업> <vt 출력> <dump> <의자 번호>"""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, cv2, vtc, views
from scipy import ndimage as ndi
from leg_votes import load_mesh, corners, thin_map, HS, VW, VH
os.environ.pop("S2S_FRAME_SHIFT", None)
job, src, dump, cid = sys.argv[1:5]; cid = int(cid)
ch = [c for c in json.load(open(os.path.join(dump, "chairs.json"), encoding="utf-8")) if c["id"] == cid][0]; sel = list(np.load(os.path.join(dump, f"chair{cid}", "vote.npz"))["frames"])
M = load_mesh(job, src); c = M["c"]; lo, hi = np.array(ch["box_min"]), np.array(ch["box_max"]); zf = M["zf"]
leg = c[(c[:, :2] >= lo[:2]).all(1) & (c[:, :2] <= hi[:2]).all(1) & (c[:, 2] > zf + 0.08) & (c[:, 2] < hi[2] - 0.08)]
rng = np.random.default_rng(0); rnd = lo + rng.random((3000, 3)) * (hi - lo)
cam = vtc.cameras(job); VS = views.load(job, cam)
for vs in (-2, -1, 0, 1):
    imgs = vtc.read_frames_exact(VS["video"], [i + vs for i in sel]); res = {t: [[], []] for t in (1, 3, 6)}
    for i in sel:
        if i + vs not in imgs: continue
        u, v, z = views.project(VS, i, corners(ch)); m = thin_map(imgs[i + vs], (u.min(), v.min(), u.max(), v.max()))
        for t in res:
            mm = ndi.maximum_filter(m, size=2 * t + 1)
            for k, P in enumerate((leg, rnd)):
                u, v, z = views.project(VS, i, P); ui, vi = (u * HS).round().astype(int), (v * HS).round().astype(int); ok = (z > 0.2) & (ui >= 0) & (vi >= 0) & (ui < mm.shape[1]) & (vi < mm.shape[0])
                res[t][k].append(mm[vi[ok], ui[ok]].mean() if ok.any() else np.nan)
    print(f"사진 밀림 {vs:+d}: " + " · ".join(f"여유 {t}px 다리 {np.nanmean(a):.2f} / 아무 칸 {np.nanmean(b):.2f}" for t, (a, b) in res.items()), f"(다리 면 {len(leg)}개)")
