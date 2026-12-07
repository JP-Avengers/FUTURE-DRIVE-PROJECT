"""네모난 면 하나에 사진을 입히는 공통 도구 (vt_shelves.py 가 씀. vt_boxes.py 안의 같은 코드를 떼어 낸 것).
면 = dict(O 왼쪽 위 모서리, U 오른쪽, W 아래쪽, wu 폭, hv 높이, N 바깥 법선).
고르기: 그 면을 정면 · 가까이 · 덜 흔들리게 본 키프레임. 쓰기: 사진의 깊이가 면과 AGREE 안으로 맞는 화소만(앞을 가린 것 · 어긋난 것 제외)."""
import os, csv, math
import numpy as np, cv2, vtc, vt
from scipy import ndimage as ndi
TS, AGREE = 0.004, 0.03
class Baker:
    def __init__(self, job, people=None):
        self.cam = cam = vtc.cameras(job); self.T = cam["T"]; N = len(self.T); w, h, self.fx, self.fy, self.cx, self.cy = cam["K"]; self.w, self.h = int(w), int(h); self.C = self.T[:, :3, 3]; self.fwd = self.T[:, :3, 2]
        od = np.array([[float(x) for x in r[:13]] for r in list(csv.reader(open(os.path.join(cam["src"], "odometry.csv"))))[1:]]); q = od[:, 5:9]
        ang = 2 * np.arccos(np.abs((q[1:] * q[:-1]).sum(1)).clip(0, 1)) / np.maximum(np.diff(od[:, 0]), 1e-4); lin = np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / np.maximum(np.diff(od[:, 0]), 1e-4); ang, lin = np.r_[ang, ang[-1]], np.r_[lin, lin[-1]]
        self.sharp = (1.0 / (1.0 + (ang[cam["row"]] / 0.35) ** 2 + (lin[cam["row"]] / 1.2) ** 2)).clip(0.15, 1); self.Kf = od[cam["row"], 9:13]; self.people = np.zeros(N, bool) if people is None else people; self.dc = {}; self.photos = {}
    def depth(self, k):
        if k not in self.dc: self.dc[k] = vtc.read_depth(self.cam["depth"][k])
        return self.dc[k]
    def texels(self, f):
        tw, th = max(2, int(math.ceil(f["wu"] / TS))), max(2, int(math.ceil(f["hv"] / TS))); ii, jj = np.meshgrid((np.arange(tw) + .5) * f["wu"] / tw, (np.arange(th) + .5) * f["hv"] / th); return f["O"] + f["U"] * ii[..., None] + f["W"] * jj[..., None]
    def agree(self, X, k):
        T = self.T[k]; Xc = (X - T[:3, 3]) @ T[:3, :3]; z = Xc[..., 2]; ok = z > 0.2; zz = np.where(ok, z, 1.0); u = np.round(Xc[..., 0] / zz * self.fx + self.cx).astype(int); v = np.round(Xc[..., 1] / zz * self.fy + self.cy).astype(int)
        ok &= (u >= 1) & (u < self.w - 1) & (v >= 1) & (v < self.h - 1); dm = self.depth(k)[v.clip(0, self.h - 1), u.clip(0, self.w - 1)]; return ok & (dm > 0.2) & (np.abs(dm - z) < AGREE), Xc
    def plan(self, f, nviews=3):
        """면을 볼 키프레임을 고름 (깊이만 읽음) → f['views']"""
        X = f["X"] = self.texels(f); ctr = f["O"] + f["U"] * f["wu"] / 2 + f["W"] * f["hv"] / 2; dv = ctr - self.C; dist = np.linalg.norm(dv, axis=1); look = (dv * self.fwd).sum(1) / dist; front = -(dv @ f["N"]) / dist
        sc = np.where((dist > 0.45) & (dist < 3.0) & (look > 0.8) & (front > 0.3) & ~self.people, front * self.sharp / (0.5 + dist), 0); cands = []
        for k in np.argsort(-sc)[:30]:
            if sc[k] <= 0: break
            if any(abs(int(k) - k2) < 8 for _, k2 in cands): continue
            cov = float(self.agree(X[::4, ::4], int(k))[0].mean())
            if cov > 0.25: cands.append((cov * sc[k], int(k)))
            if len(cands) >= 6: break
        f["views"] = [k for _, k in sorted(cands, reverse=True)[:nviews]]; return f["views"]
    def load(self, ks):
        need = sorted(set(ks) - set(self.photos)); fr = vt.read_frames(self.cam["video"], [self.cam["row"][k] for k in need])
        for k in need:
            if int(self.cam["row"][k]) in fr: self.photos[k] = fr[int(self.cam["row"][k])]
    def bake(self, f):
        """→ f['tex'] (uint8) · f['got'] (사진이 덮은 텍셀) · f['photo_frac']. 둘째 사진부터는 겹친 곳에서 밝기를 맞춰 빈 곳만 채움."""
        X = f["X"]; th, tw = X.shape[:2]; tex = np.zeros((th, tw, 3), np.float32); got = np.zeros((th, tw), bool); used = []
        for k in f["views"]:
            if k not in self.photos: continue
            ok, Xc = self.agree(X, k); z = np.where(Xc[..., 2] > 0.2, Xc[..., 2], 1.0); K = self.Kf[k]; mx = (Xc[..., 0] / z * K[0] + K[2]).astype(np.float32); my = (Xc[..., 1] / z * K[1] + K[3]).astype(np.float32); H_, W_ = self.photos[k].shape[:2]
            ok &= (mx > 2) & (mx < W_ - 3) & (my > 2) & (my < H_ - 3); ok = ndi.binary_opening(ok, iterations=1)
            if ok.mean() < 0.1: continue
            col = cv2.remap(self.photos[k], mx, my, cv2.INTER_LINEAR).astype(np.float32); both = ok & got
            if got.any():
                if both.sum() < 50: continue
                col *= np.clip(np.median(tex[both], 0) / np.maximum(np.median(col[both], 0), 1.0), 0.7, 1.4)
            new = ok & ~got; tex[new] = col[new]; got |= new; used.append(k)
            if got.mean() > 0.97: break
        f["photo_frac"] = float(got.mean()); f["used"] = used
        if got.mean() > 0.5 and not got.all(): tex = cv2.inpaint(np.clip(tex, 0, 255).astype(np.uint8), (~got).astype(np.uint8), 5, cv2.INPAINT_TELEA).astype(np.float32)
        f["tex"] = np.clip(tex, 0, 255).astype(np.uint8); f["got"] = got; return f
def phantom(B, pts, center, reach=3.5, step=2, thru=0.05, hit=0.03, need=3):
    """깊이 원본으로 '없는 면' 가려내기: 점마다, 그 점을 화면에 담은 키프레임에서 깊이가 그 점보다 thru 넘게 뒤이면(카메라가 그 자리를 뚫고 뒤를 봄) '뚫림', hit 안이면 '맞음'.
    뚫림이 need 번 넘고 맞음의 두 배보다 많으면 없는 면(여러 번 지나가며 어긋나게 겹쳐 쌓인 층 · 부푼 껍질). 가려졌거나 본 적 없는 점은 건드리지 않음. → (없는 면 표시, 뚫림 수, 맞음 수)"""
    pts = np.asarray(pts, np.float32); th = np.zeros(len(pts), np.int32); ht = np.zeros(len(pts), np.int32); center = np.asarray(center, float)
    for k in range(0, len(B.T), step):
        if B.people[k] or np.linalg.norm(B.T[k][:2, 3] - center[:2]) > reach: continue
        T = B.T[k]; Xc = (pts - T[:3, 3]) @ T[:3, :3]; z = Xc[:, 2]; ok = z > 0.25
        if not ok.any(): continue
        u = np.round(Xc[:, 0] / np.where(ok, z, 1) * B.fx + B.cx).astype(int); v = np.round(Xc[:, 1] / np.where(ok, z, 1) * B.fy + B.cy).astype(int); ok &= (u >= 2) & (u < B.w - 2) & (v >= 2) & (v < B.h - 2)
        if not ok.any(): continue
        D = B.depth(k); i = np.flatnonzero(ok); d = np.minimum.reduce([D[v[i] + dv, u[i] + du] for dv, du in ((0, 0), (0, 1), (0, -1), (1, 0), (-1, 0))]); dm = D[v[i], u[i]]      # 둘레 화소 가운데 가장 가까운 깊이로 '뚫림'을 판정 (윤곽에서 잘못 뚫렸다고 보지 않게)
        th[i] += (d > 0.2) & (d > z[i] + thru); ht[i] += (dm > 0.2) & (np.abs(dm - z[i]) <= hit)
    return (th >= need) & (th > 2 * ht), th, ht
def passes(B, center, radius, z0, z1, max_s=30.0, gap=5.0, reach=4.0, top=3):
    """그 자리(가운데 · 반경 · 높이 범위)를 본 '한 번 지나간 구간'들을 많이 본 차례로 → [키프레임 번호 배열, ...] (구간 = 5초 안으로 이어지고 30초를 넘지 않는 묶음).
    여러 구간을 섞으면 어긋난 층이 겹치므로(one_segment/RESULT.md) 구간 하나씩을 '그때 본 그대로'의 기준으로 씀."""
    center = np.asarray(center, float); t = np.asarray(B.cam["t"]); cnt = np.zeros(len(B.T), np.int32); uu, vv = np.meshgrid(np.arange(0, B.w, 3), np.arange(0, B.h, 3)); uu, vv = uu.ravel(), vv.ravel()
    for k in range(len(B.T)):
        if B.people[k] or np.linalg.norm(B.T[k][:2, 3] - center) > reach: continue
        z = B.depth(k)[vv, uu]; ok = z > 0.2; X = np.stack([(uu[ok] - B.cx) / B.fx * z[ok], (vv[ok] - B.cy) / B.fy * z[ok], z[ok]], 1) @ B.T[k][:3, :3].T + B.T[k][:3, 3]
        cnt[k] = int(((np.linalg.norm(X[:, :2] - center, axis=1) < radius) & (X[:, 2] > z0) & (X[:, 2] < z1)).sum())
    ks = np.flatnonzero(cnt >= 30); runs = []; a = 0
    for j in range(1, len(ks) + 1):
        if j == len(ks) or t[ks[j]] - t[ks[j - 1]] > gap or t[ks[j]] - t[ks[a]] > max_s: runs.append((int(cnt[ks[a:j]].sum()), ks[a:j])); a = j
    return [r for _, r in sorted(runs, key=lambda r: -r[0])[:top]]
def pass_hits(B, pts, ks, tol=0.02):
    """구간 ks 의 깊이로 본 점들의 상태 → (화면에 담긴 횟수, 깊이가 tol 안으로 맞은 횟수)"""
    pts = np.asarray(pts, np.float32); inview = np.zeros(len(pts), np.int32); hit = np.zeros(len(pts), np.int32)
    for k in ks:
        T = B.T[k]; Xc = (pts - T[:3, 3]) @ T[:3, :3]; z = Xc[:, 2]; ok = z > 0.25; u = np.round(Xc[:, 0] / np.where(ok, z, 1) * B.fx + B.cx).astype(int); v = np.round(Xc[:, 1] / np.where(ok, z, 1) * B.fy + B.cy).astype(int); ok &= (u >= 2) & (u < B.w - 2) & (v >= 2) & (v < B.h - 2)
        if not ok.any(): continue
        D = B.depth(k); i = np.flatnonzero(ok); dd = np.minimum.reduce([np.abs(np.where(D[v[i] + a, u[i] + b] > 0.2, D[v[i] + a, u[i] + b], 99.0) - z[i]) for a, b in ((0, 0), (0, 1), (0, -1), (1, 0), (-1, 0))]); inview[i] += 1; hit[i] += dd <= tol
    return inview, hit
def pass_states(B, pts, ks, tol=0.03):
    """구간 ks 의 깊이로 본 점들의 상태를 셈 → (맞음: 깊이가 tol 안, 뚫림: 깊이가 tol 넘게 뒤 = 카메라가 그 자리를 지나 뒤를 봄, 가림: 깊이가 tol 넘게 앞 = 다른 것에 가려짐)"""
    pts = np.asarray(pts, np.float32); hit = np.zeros(len(pts), np.int32); thru = np.zeros(len(pts), np.int32); occ = np.zeros(len(pts), np.int32)
    for k in ks:
        T = B.T[k]; Xc = (pts - T[:3, 3]) @ T[:3, :3]; z = Xc[:, 2]; ok = z > 0.25; u = np.round(Xc[:, 0] / np.where(ok, z, 1) * B.fx + B.cx).astype(int); v = np.round(Xc[:, 1] / np.where(ok, z, 1) * B.fy + B.cy).astype(int); ok &= (u >= 2) & (u < B.w - 2) & (v >= 2) & (v < B.h - 2)
        if not ok.any(): continue
        D = B.depth(k); i = np.flatnonzero(ok); nb = np.stack([D[v[i] + a, u[i] + b] for a, b in ((0, 0), (0, 1), (0, -1), (1, 0), (-1, 0))]); val = nb > 0.2; dz = np.where(val, nb - z[i], np.nan)
        any_ = val.any(0); h_ = (np.abs(dz) <= tol).any(0); t_ = any_ & ~h_ & (np.nanmin(np.where(val, dz, np.inf), 0) > tol); hit[i] += h_; thru[i] += t_; occ[i] += any_ & ~h_ & ~t_
    return hit, thru, occ
def atlas_mesh(faces, med, max_w=2048):
    """면들의 텍스쳐를 한 장에 줄지어 넣고 (v, f, uv, 그림) 을 만듦. 사진이 절반도 안 덮인 면 · 'solid' 면은 f['mt'](스캔 색 텍스쳐)가 있으면 그것, 없으면 med 색."""
    for f in faces:
        if f.get("solid") or f.get("photo_frac", 0) <= 0.5: f["t"] = f["mt"] if "mt" in f else np.tile(np.asarray(f.get("color", med), np.uint8), (4, 4, 1))
        else: f["t"] = f["tex"]
    x = y = rowh = 0; pos = []
    for f in faces:
        th, tw = f["t"].shape[:2]
        if x + tw + 4 > max_w and x > 0: x = 0; y += rowh + 4; rowh = 0
        pos.append((x + 2, y + 2)); x += tw + 4; rowh = max(rowh, th)
    Wt = max(px + f["t"].shape[1] + 2 for (px, _), f in zip(pos, faces)); Ht = y + rowh + 4; img = np.zeros((Ht, Wt, 3), np.uint8); img[:] = np.asarray(med, np.uint8); vs, fs, uvs, base = [], [], [], 0
    for (px, py), f in zip(pos, faces):
        t = f["t"]; th, tw = t.shape[:2]; img[py - 2:py + th + 2, px - 2:px + tw + 2] = cv2.copyMakeBorder(t, 2, 2, 2, 2, cv2.BORDER_REPLICATE)
        O, U, W_ = f["O"], f["U"], f["W"]; v = np.array([O, O + U * f["wu"], O + U * f["wu"] + W_ * f["hv"], O + W_ * f["hv"]]) + f["N"] * 0.002; i_ = 0.5                           # 텍셀 가운데에서 가운데까지
        uv = np.array([[(px + i_) / Wt, 1 - (py + i_) / Ht], [(px + tw - i_) / Wt, 1 - (py + i_) / Ht], [(px + tw - i_) / Wt, 1 - (py + th - i_) / Ht], [(px + i_) / Wt, 1 - (py + th - i_) / Ht]])
        tri = np.array([[0, 1, 2], [0, 2, 3]]) if np.cross(U, W_) @ f["N"] > 0 else np.array([[0, 2, 1], [0, 3, 2]]); vs.append(v); fs.append(tri + base); uvs.append(uv); base += 4
    return np.vstack(vs).astype(np.float32), np.vstack(fs), np.vstack(uvs).astype(np.float32), img
def mesh_tex(f, tree, colors, med, cell=0.02, reach=0.06):
    """면 위 2 cm 칸마다 가장 가까운 스캔 정점의 색(reach 안) → 작은 텍스쳐 (uint8). 사진이 없는 면에 씀: 모양만 곧게 하고 색은 스캔 그대로."""
    nu, nv = max(1, int(math.ceil(f["wu"] / cell))), max(1, int(math.ceil(f["hv"] / cell))); ii, jj = np.meshgrid((np.arange(nu) + .5) * f["wu"] / nu, (np.arange(nv) + .5) * f["hv"] / nv)
    pts = f["O"] + f["U"] * ii[..., None] + f["W"] * jj[..., None]; d, idx = tree.query(pts.reshape(-1, 3), distance_upper_bound=reach); ok = np.isfinite(d); col = np.tile(np.asarray(med, np.float32), (len(d), 1))
    if ok.any(): col[ok] = colors[idx[ok]]; col[~ok] = np.median(col[ok], 0)
    f["mt"] = np.clip(col.reshape(nv, nu, 3), 0, 255).astype(np.uint8); f["mt_found"] = float(ok.mean()); return f["mt"]
def earclip(P):
    """단순 다각형(시계 반대 방향, N×2) → 삼각형 번호 (N−2)×3. 오목한 꼴(ㄱ자 책상)도 됨."""
    P = np.asarray(P, float); idx = list(range(len(P))); tris = []; cr = lambda a, b, c_: (b[0] - a[0]) * (c_[1] - a[1]) - (b[1] - a[1]) * (c_[0] - a[0]); guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1; done = False
        for q in range(len(idx)):
            i, j, k = idx[q - 1], idx[q], idx[(q + 1) % len(idx)]; a, b, c_ = P[i], P[j], P[k]
            if cr(a, b, c_) <= 1e-12: continue
            if any(cr(a, b, P[m]) >= 0 and cr(b, c_, P[m]) >= 0 and cr(c_, a, P[m]) >= 0 for m in idx if m not in (i, j, k)): continue
            tris.append((i, j, k)); idx.pop(q); done = True; break
        if not done: idx.pop(0)                                    # 퇴화한 꼭짓점
    if len(idx) == 3: tris.append(tuple(idx))
    return np.array(tris, int)
def clean_kill(c, ar, inside, near, flat, core=None, reach=0.05, min_obj=0.01):
    """새 면으로 바꾼 것 둘레의 원래 면 가운데 지울 것 (vt_shelves.py 에서 잰 규칙).
    near = 새 면에서 가까운 면 · flat = 그 가운데 새 면과 나란한 면 · core = 무조건 지울 면 · inside = 따져 볼 범위.
    물건에 붙지 않은 near 는 모두 지움(뭉개진 껍질). 물건에 붙은 near 는 flat 만 지움(물건 옆면은 새 면 속으로 파묻히게 둠 — 삼각형 단위로 자르면 톱니가 남음).
    물건 = near 밖의 면 가운데 한 덩어리 넓이가 min_obj 넘는 것. 그보다 작은 덩어리는 부스러기로 보고 지움."""
    import open3d as o3d
    from scipy.spatial import cKDTree
    core = np.zeros(len(c), bool) if core is None else core; far = inside & ~near; fi = np.flatnonzero(far); kill = core.copy()
    if len(fi):
        cl = np.array(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(c[fi])).cluster_dbscan(0.03, 5)); big = np.zeros(len(fi), bool)
        for q in range(cl.max() + 1): big[cl == q] = ar[fi[cl == q]].sum() >= min_obj
        kill[fi[~big]] = True; far[fi[~big]] = False
    rest = np.flatnonzero(near & ~core)
    if len(rest):
        att = cKDTree(c[far]).query(c[rest], distance_upper_bound=reach)[0] <= reach if far.any() else np.zeros(len(rest), bool); kill[rest] = ~att | flat[rest]
    return kill
