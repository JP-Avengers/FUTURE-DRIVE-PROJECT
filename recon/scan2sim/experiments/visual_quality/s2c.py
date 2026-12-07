"""공통 도구 (시험용, 저장소 밖). 모든 작업이 같은 자료 읽기 · 같은 지표 · 같은 그림으로 판정받게 함.
좌표: '맵 좌표' = 엔진 맵 폴더의 세계 (Z 위, m) — build/mesh_raw.ply 와 자세 P (N×4×4, 카메라 광학(x 오른쪽·y 아래·z 앞) → 맵) 가 모두 이 좌표.
쓰는 법:  import sys; sys.path.insert(0, r"<이 폴더>"); import s2c
"""
import os, sys, json, math, glob, csv, time
import numpy as np, cv2, open3d as o3d
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))        # recon/
sys.path.insert(0, REPO)
from scan2sim import stray_mesh, stray_quality, stray_fix
LAB = os.environ.get("S2S_LAB_JOB", "")            # 엔진을 돌린 작업 폴더 — 연구실 12분 촬영 (키프레임 1999). 촬영본은 저장소에 없음
CORRIDOR = os.environ.get("S2S_CORRIDOR_JOB", "")  # 엔진을 돌린 작업 폴더 — 복도 2.4분 촬영 (키프레임 1524)
BINS = [(0, 3), (3, 10), (10, 30), (30, 60), (60, 120), (120, 240), (240, 480), (480, 900)]

def load(job):
    """→ dict: fr (엔진 read_map 결과: times · poses · ids · color · depth 경로 · intrinsic) · t · P_raw (ARKit 그대로) · P_fix (엔진 보정 뒤 = 지금 메쉬를 만든 자세)
    · K=(w,h,fx,fy,cx,cy) 깊이 크기(256×192) · video (rgb.mp4) · row (키프레임 → 영상 줄 번호) · Kfull (줄마다 fx,fy,cx,cy, 1920×1440) · T_scene (맵 → USD 씬)"""
    mp, bd = os.path.join(job, "input_map"), os.path.join(job, "build")
    fr = stray_mesh.read_map(mp); info, _ = stray_quality._pose_fix(mp, bd)
    P_fix = np.asarray(stray_fix.apply_fix(fr["times"], fr["poses"], info) if info else fr["poses"])
    src = [os.path.dirname(p) for p in glob.glob(os.path.join(mp, "_unzip", "**", "odometry.csv"), recursive=True)][0]
    od = np.array([[float(x) for x in r[:13]] for r in list(csv.reader(open(os.path.join(src, "odometry.csv"))))[1:]])
    row = np.clip(np.searchsorted(od[:, 0], fr["times"]), 0, len(od) - 1)
    row = np.where(np.abs(od[np.clip(row - 1, 0, len(od) - 1), 0] - fr["times"]) < np.abs(od[row, 0] - fr["times"]), np.clip(row - 1, 0, len(od) - 1), row)
    T = np.array(json.load(open(os.path.join(bd, "transform.json"), encoding="utf-8"))["T_input_to_scene"])
    return dict(job=job, mp=mp, bd=bd, fr=fr, t=np.asarray(fr["times"]), P_raw=np.asarray(fr["poses"]), P_fix=P_fix, K=fr["intrinsic"], src=src,
                video=os.path.join(src, "rgb.mp4"), row=row, Kfull=od[row, 9:13], odometry=od, T_scene=T, mesh=os.path.join(bd, "mesh_raw.ply"))

def depth(d, k):
    """키프레임 k 의 깊이 (m, float32, 256×192, 0 = 없음 — 엔진이 신뢰도 규칙으로 이미 거른 것)"""
    return cv2.imread(d["fr"]["depth"][k], cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0

def color_small(d, k):
    return cv2.imread(d["fr"]["color"][k])[:, :, ::-1]

def read_frames(video, rows):
    """영상에서 줄 번호의 원본 프레임 (1920×1440 RGB) → {줄: 그림}. 차례대로 읽음 (정확)"""
    rows = sorted(set(int(r) for r in rows)); out = {}; cap = cv2.VideoCapture(video); i = 0
    # 프레임 간격이 고르지 않은 영상(예: 평균 55.9 fps — 촬영 중 프레임이 빠진 것)은 번호로 건너뛰면 엉뚱한 시각의 프레임이 나온다 (강의실 촬영에서 바닥에 의자 사진이 붙음). 그런 영상은 처음부터 차례대로만 읽음.
    seq = min(abs(cap.get(cv2.CAP_PROP_FPS) - f_) for f_ in (24, 25, 30, 50, 60, 120)) > 0.2
    for r in rows:
        if r - i > 90 and not seq:
            cap.set(cv2.CAP_PROP_POS_FRAMES, r - 45); i = int(round(cap.get(cv2.CAP_PROP_POS_FRAMES)))
            if i > r - 5 or i < 0: cap.release(); cap = cv2.VideoCapture(video); i = 0
        while i < r: cap.grab(); i += 1
        ok, f = cap.read(); i += 1
        if ok: out[r] = f[:, :, ::-1].copy()
    cap.release(); return out

def build_mesh(d, P, out_dir, voxel=0.02, depth_map_root=None):
    """자세 P 로 엔진의 메쉬 만들기를 그대로 돌림 → <out_dir>/mesh_raw.ply (맵 좌표). depth_map_root = 깊이를 바꾼 맵 폴더를 쓸 때"""
    t = d["t"]; fixed = {round(float(a), 6): T for a, T in zip(t, P)}
    pf = lambda times, poses: (np.array([fixed[round(float(a), 6)] for a in times]), dict(method="given", applied=True, status="applied", steps=[]))
    stray_mesh.build(depth_map_root or d["mp"], out_dir, voxel=voxel, log=lambda s: None, pose_fix=pf, capture=None)
    return os.path.join(out_dir, "mesh_raw.ply")

# ───────── 지표 1: 시간 차별 어긋남 (자세가 맞으면 깊이 잡음 1~2 cm 만 남음)
def driftcurve(d, P, step=8, max_pairs=500, seed=0):
    """같은 면을 본 두 키프레임: 한 장의 깊이 점을 다른 장으로 옮겨 그 장이 잰 깊이와 견준 차 (cm) — 두 장의 시간 차 구간별 중앙값 · 90% 값.
    → [dict(gap_s, pairs, med_cm, p90_cm)]. 같은 seed 면 같은 쌍을 뽑으므로 자세끼리 견줄 수 있음"""
    fr = d["fr"]; w, h, fx, fy, cx, cy = d["K"]; ks = np.arange(0, len(fr["ids"]), step); t = d["t"][ks]
    u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8)); u, v = u.ravel(), v.ravel(); D = [depth(d, k) for k in ks]
    def pair(a, b):
        z = D[a][v, u]; m = (z > 0.3) & (z < 3.5); z = z[m]
        if len(z) < 100: return None
        X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ P[ks[a]][:3, :3].T + P[ks[a]][:3, 3]
        Xc = (X - P[ks[b]][:3, 3]) @ P[ks[b]][:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
        uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
        inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
        if inb.sum() < 120: return None
        dd = D[b][vv[inb], uu[inb]]; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); near = e < 0.4
        if near.sum() < 80 or near.mean() < 0.5: return None      # 같은 면을 본 쌍만
        return float(np.median(e[near]))
    rng = np.random.default_rng(seed); out = []
    for lo, hi in BINS:
        I, J = np.nonzero((t[None, :] - t[:, None] > lo) & (t[None, :] - t[:, None] <= hi))
        if not len(I): continue
        sel = rng.permutation(len(I))[:3000]; r = []
        for a, b in zip(I[sel], J[sel]):
            e = pair(a, b)
            if e is not None: r.append(e)
            if len(r) >= max_pairs: break
        out.append(dict(gap_s=f"{lo}-{hi}", pairs=len(r), med_cm=round(100 * float(np.median(r)), 2) if len(r) >= 20 else None, p90_cm=round(100 * float(np.percentile(r, 90)), 2) if len(r) >= 20 else None))
    return out

def drift_score(curve):
    """한 줄 요약: short = 3초 안 (깊이 잡음 수준) · long = 2분 넘는 구간들의 중앙값 평균 (쌍 수로 가중) · ratio = long / short. 합격 기준: ratio ≤ 1.5"""
    g = {c["gap_s"]: c for c in curve}; s = g.get("0-3", {}).get("med_cm")
    L = [(c["med_cm"], c["pairs"]) for c in curve if c["med_cm"] is not None and int(c["gap_s"].split("-")[0]) >= 120]
    l = float(np.average([a for a, _ in L], weights=[b for _, b in L])) if L else None
    return dict(short_cm=s, long_cm=None if l is None else round(l, 2), ratio=None if not (s and l) else round(l / s, 2))

# ───────── 지표 2: 뚫고 본 비율 (공중에 뜬 조각 · 겹쳐 생긴 가짜 면이 많을수록 큼)
def violation_rate(d, mesh_or_vf, P, every=10, n_vert=200000, margin=0.05, min_frames=3, seed=0):
    """메쉬 정점 가운데, 키프레임 min_frames 장 넘게가 '그 점보다 margin 넘게 뒤쪽 면을 봤다'(= 그 점을 뚫고 봤다)는 정점의 비율 (%)"""
    V = np.asarray(o3d.io.read_triangle_mesh(mesh_or_vf).vertices) if isinstance(mesh_or_vf, str) else np.asarray(mesh_or_vf[0])
    rng = np.random.default_rng(seed); V = V[rng.permutation(len(V))[:n_vert]].astype(np.float32); w, h, fx, fy, cx, cy = d["K"]
    viol = np.zeros(len(V), np.int32); seen = np.zeros(len(V), np.int32)
    for k in range(0, len(P), every):
        X = (V - P[k][:3, 3].astype(np.float32)) @ P[k][:3, :3].astype(np.float32); z = X[:, 2]; ok = (z > 0.3) & (z < 4.0)
        uu, vv = np.round(X[:, 0] / np.maximum(z, 1e-3) * fx + cx).astype(int), np.round(X[:, 1] / np.maximum(z, 1e-3) * fy + cy).astype(int)
        ok &= (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h); idx = np.nonzero(ok)[0]
        dd = depth(d, k)[vv[idx], uu[idx]]; val = dd > 0.3
        seen[idx[val]] += 1; viol[idx[val & (dd > z[idx] + margin)]] += 1
    return dict(violated_pct=round(100 * float((viol >= min_frames).mean()), 2), vertices=len(V), seen_pct=round(100 * float((seen > 0).mean()), 1))

def components(mesh_path):
    """이어진 조각 통계 → 조각 수 · 삼각형 200개 미만 조각 수 · 그 넓이 비율 (%)"""
    m = o3d.io.read_triangle_mesh(mesh_path); ids, cnt, area = m.cluster_connected_triangles(); cnt, area = np.asarray(cnt), np.asarray(area)
    return dict(pieces=int(len(cnt)), small_pieces=int((cnt < 200).sum()), small_area_pct=round(100 * float(area[cnt < 200].sum() / max(area.sum(), 1e-9)), 2), triangles=int(cnt.sum()))

# ───────── 그림: 실제 사진 | 메쉬들 (같은 카메라 자리)
class Scene:
    def __init__(self, V, F, C=None):
        self.V, self.F = np.asarray(V, np.float32), np.asarray(F, np.uint32); self.C = np.asarray(C, np.float32) if C is not None and len(C) == len(V) else np.full((len(V), 3), .7, np.float32)
        self.sc = o3d.t.geometry.RaycastingScene(); self.sc.add_triangles(o3d.core.Tensor(self.V), o3d.core.Tensor(self.F))
    def view(self, T, K, size):
        w, h, fx, fy, cx, cy = K; W, H = size; s = W / w
        u, v = np.meshgrid((np.arange(W) + .5) / s - .5, (np.arange(H) + .5) / s - .5); dc = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], -1); n = np.linalg.norm(dc, axis=-1, keepdims=True)
        rays = np.concatenate([np.broadcast_to(T[:3, 3], dc.shape), (dc / n) @ T[:3, :3].T], -1).astype(np.float32)
        a = self.sc.cast_rays(o3d.core.Tensor(rays)); t = a["t_hit"].numpy(); hit = np.isfinite(t); img = np.ones((H, W, 3), np.float32)
        f = self.F[a["primitive_ids"].numpy()[hit]]; b = a["primitive_uvs"].numpy()[hit]; w1, w2 = b[:, :1], b[:, 1:2]
        img[hit] = self.C[f[:, 0]] * (1 - w1 - w2) + self.C[f[:, 1]] * w1 + self.C[f[:, 2]] * w2
        return (np.clip(img, 0, 1) * 255).astype(np.uint8), hit, t / n[..., 0]

def scene_from_ply(p):
    m = o3d.io.read_triangle_mesh(p); return Scene(m.vertices, m.triangles, m.vertex_colors)

def compare(d, items, ks, png, size=(800, 600)):
    """items = [(라벨(영문 — 한글은 그림에 안 찍힘), ply 경로, 그 메쉬를 볼 자세 P)] → 줄마다 [실제 사진 | 메쉬들] 그림. ks = 키프레임 번호들.
    눈으로 볼 좋은 자리 (연구실): 0 1278 1446 (방 전체) · 79 (탁자와 의자 가까이) · 1032 (문과 책장) · 1650 (천장과 블라인드)"""
    def lab(img, s):
        img = img.copy(); cv2.rectangle(img, (0, 0), (10 + 12 * len(s), 26), (0, 0, 0), -1); cv2.putText(img, s, (6, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA); return img
    fr = read_frames(d["video"], [d["row"][k] for k in ks]); sc = [(n, scene_from_ply(p), P) for n, p, P in items]; rows = []
    for k in ks:
        row = [lab(cv2.resize(fr[int(d["row"][k])], size, interpolation=cv2.INTER_AREA), f"photo #{k}")]
        row += [lab(s.view(P[k], d["K"], size)[0], n) for n, s, P in sc]; rows.append(np.hstack(row))
    cv2.imwrite(png, np.vstack(rows)[:, :, ::-1]); return png
