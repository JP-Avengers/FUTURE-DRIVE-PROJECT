"""시험: 구간끼리 맞추기 — 촬영을 12초 구간으로 나눠 구간마다 포인트 클라우드를 만들고, 겹치는 구간끼리 ICP 로 맞춘 뒤 전체를 한꺼번에 푼다 (pose graph).
같은 곳을 여러 번 지나가며 생긴 어긋남을 줄여 물체가 겹쳐 뭉개지는 것을 막는다.  python fragreg.py <작업> <출력 폴더> [구간 초=12]"""
import sys, os, json, time, numpy as np, cv2, open3d as o3d
from scipy.spatial.transform import Rotation as Rot, Slerp
import vtc
from scan2sim import stray_mesh, stray_quality, stray_fix
reg = o3d.pipelines.registration

def load(job):
    mp, bd = os.path.join(job, "input_map"), os.path.join(job, "build")
    fr = stray_mesh.read_map(mp); info, _ = stray_quality._pose_fix(mp, bd)
    P = stray_fix.apply_fix(fr["times"], fr["poses"], info) if info else fr["poses"]
    return mp, fr, np.asarray(P)

def cloud(fr, P, ks, step=2, vox=0.03):
    w, h, fx, fy, cx, cy = fr["intrinsic"]; u, v = np.meshgrid(np.arange(0, w, step), np.arange(0, h, step)); pts, cols = [], []
    for k in ks:
        D = cv2.imread(fr["depth"][k], cv2.IMREAD_UNCHANGED)[::step, ::step].astype(np.float32) / 1000; m = (D > 0.2) & (D < 4.0)
        if m.sum() < 50: continue
        z = D[m]; X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ P[k][:3, :3].T + P[k][:3, 3]
        C = cv2.imread(fr["color"][k])[::step, ::step][m][:, ::-1] / 255.0
        pts.append(X); cols.append(C)
    pc = o3d.geometry.PointCloud()
    if not pts: return pc
    pc.points = o3d.utility.Vector3dVector(np.vstack(pts)); pc.colors = o3d.utility.Vector3dVector(np.vstack(cols))
    pc = pc.voxel_down_sample(vox); pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.12, max_nn=30))
    return pc

def icp(src, tgt):
    T = np.eye(4)
    for d in (0.30, 0.12, 0.05):
        r = reg.registration_icp(src, tgt, d, T, reg.TransformationEstimationPointToPlane(), reg.ICPConvergenceCriteria(max_iteration=40)); T = r.transformation
    info = reg.get_information_matrix_from_point_clouds(src, tgt, 0.05, T)
    return T, r.fitness, r.inlier_rmse, info

def run(job, out, seg_s=12.0, log=print):
    os.makedirs(out, exist_ok=True); t0 = time.time(); mp, fr, P = load(job); t = fr["times"]; N = len(t)
    edges = np.arange(t[0], t[-1] + seg_s, seg_s); fid = np.clip(np.searchsorted(edges, t, side="right") - 1, 0, len(edges) - 2)
    segs = [np.nonzero(fid == f)[0] for f in range(len(edges) - 1)]; segs = [s for s in segs if len(s) >= 3]
    pcs = [cloud(fr, P, s) for s in segs]; keep = [i for i, p in enumerate(pcs) if len(p.points) > 500]; segs, pcs = [segs[i] for i in keep], [pcs[i] for i in keep]
    F = len(pcs); log(f"구간 {F}개 (각 {seg_s:.0f}초) · 포인트 {sum(len(p.points) for p in pcs):,} · {time.time() - t0:.0f}s")
    vs = [set(map(tuple, np.unique(np.floor(np.asarray(p.points) / 0.2).astype(int), axis=0))) for p in pcs]
    pg = reg.PoseGraph(); [pg.nodes.append(reg.PoseGraphNode(np.eye(4))) for _ in range(F)]; n_loop = n_try = 0; moves = []
    for i in range(F):
        for j in range(i + 1, F):
            ov = len(vs[i] & vs[j]) / max(1, min(len(vs[i]), len(vs[j])))
            if j != i + 1 and ov < 0.3: continue
            n_try += 1; T, fit, rmse, info = icp(pcs[j], pcs[i])          # j 를 i 에 맞춤
            ang = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1))); tr = np.linalg.norm(T[:3, 3])
            if j == i + 1:
                ok = fit > 0.3 and tr < 0.3 and ang < 5
                pg.edges.append(reg.PoseGraphEdge(j, i, T if ok else np.eye(4), info if ok else np.eye(6) * 100, uncertain=False))
            elif fit > 0.45 and rmse < 0.03 and tr < 1.0 and ang < 12:
                pg.edges.append(reg.PoseGraphEdge(j, i, T, info, uncertain=True)); n_loop += 1; moves.append(tr)
    log(f"맞춰 본 쌍 {n_try} · 받아들인 되돌아옴 {n_loop} (옮긴 거리 중앙값 {100 * np.median(moves) if moves else 0:.1f} cm · 최대 {100 * max(moves) if moves else 0:.1f} cm) · {time.time() - t0:.0f}s")
    opt = reg.GlobalOptimizationOption(max_correspondence_distance=0.05, edge_prune_threshold=0.25, preference_loop_closure=1.0, reference_node=0)
    reg.global_optimization(pg, reg.GlobalOptimizationLevenbergMarquardt(), reg.GlobalOptimizationConvergenceCriteria(), opt)
    G = np.array([n.pose for n in pg.nodes]); mv = np.linalg.norm(G[:, :3, 3], axis=1)
    log(f"구간이 옮겨진 거리: 중앙값 {100 * np.median(mv):.1f} cm · 최대 {100 * mv.max():.1f} cm · {time.time() - t0:.0f}s")
    # 프레임마다: 구간 가운데 시각 사이를 부드럽게 이어 줌
    ct = np.array([t[s].mean() for s in segs]); sl = Slerp(ct, Rot.from_matrix(G[:, :3, :3])) if F > 1 else None
    tc = np.clip(t, ct[0], ct[-1]); Rk = sl(tc).as_matrix() if sl else np.tile(np.eye(3), (N, 1, 1)); tk = np.stack([np.interp(tc, ct, G[:, a, 3]) for a in range(3)], 1)
    P2 = P.copy(); P2[:, :3, :3] = np.einsum("nij,njk->nik", Rk, P[:, :3, :3]); P2[:, :3, 3] = np.einsum("nij,nj->ni", Rk, P[:, :3, 3]) + tk
    np.save(os.path.join(out, "poses_fixed.npy"), P2); np.save(os.path.join(out, "times.npy"), t)
    fixed = {round(float(a), 6): T for a, T in zip(t, P2)}
    pf = lambda times, poses: (np.array([fixed[round(float(a), 6)] for a in times]), dict(method="given", applied=True, status="applied", steps=[]))
    t1 = time.time(); meta = stray_mesh.build(mp, os.path.join(out, "build"), log=lambda s: None, pose_fix=pf, capture=None)
    log(f"맞추기 {t1 - t0:.0f}s · 메쉬 {time.time() - t1:.0f}s · 삼각형 {meta['triangles']:,}")
    return P, P2, fr

def selfcheck(mesh_path, fr, P, every=25):
    """메쉬를 키프레임 자리에서 본 깊이와 그 키프레임이 잰 깊이의 차 → (중앙값 cm, 2 cm 안 비율) — 작을수록 관측끼리 잘 맞은 것"""
    m = o3d.io.read_triangle_mesh(mesh_path); sc = vtc.Scene([(np.asarray(m.vertices).astype(np.float32), np.asarray(m.triangles), None, None, -1)])
    e = []
    for k in range(0, len(P), every):
        _, hit, z = sc.view(P[k], fr["intrinsic"], None); D = vtc.read_depth(fr["depth"][k]); ok = hit & (D > 0.2) & (D < 4)
        e.append(np.abs(z - D)[ok])
    e = np.concatenate(e); return round(100 * float(np.median(e)), 2), round(100 * float((e < 0.02).mean()), 1)

if __name__ == "__main__":
    job, out = sys.argv[1], sys.argv[2]; P, P2, fr = run(job, out, float(sys.argv[3]) if len(sys.argv) > 3 else 12.0)
    print("지금 메쉬  : 깊이 차 중앙값 cm · 2 cm 안 %", selfcheck(os.path.join(job, "build", "mesh_raw.ply"), fr, P))
    print("맞춘 뒤 메쉬:", selfcheck(os.path.join(out, "build", "mesh_raw.ply"), fr, P2))
