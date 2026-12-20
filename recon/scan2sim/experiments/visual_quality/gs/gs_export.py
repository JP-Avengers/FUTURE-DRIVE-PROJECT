"""엔진 작업 폴더 → gsplat(examples/simple_trainer.py)이 읽는 COLMAP 형식 데이터셋.

SfM 을 다시 돌리지 않는다. 엔진이 메쉬를 만들 때 쓴 자세(s2c.load 의 P_fix)를 그대로 내보내므로 3DGS 와 메쉬(build/mesh_raw.ply)가 같은 좌표(맵 좌표 — Z 위, m)에 놓인다.
학습할 때 --no-normalize-world-space 를 꼭 줄 것(안 주면 gsplat 이 장면을 돌리고 줄여 메쉬와 어긋난다).

    python gs_export.py <작업 폴더> <데이터셋 폴더> [--scale 2] [--init-points 400000] [--test-every 8] [--every 1]

만드는 것
    <데이터셋>/images/kf_00000.png …   엔진의 원래 크기 키프레임(keyframes/full, 1920×1440)을 1/scale 로 줄인 것 (scale 1 이면 원본 JPEG 그대로)
    <데이터셋>/sparse/0/cameras.bin    사진마다 카메라 하나 (PINHOLE) — 아이폰이 프레임마다 적은 fx · fy · cx · cy (odometry.csv)
    <데이터셋>/sparse/0/images.bin     사진마다 자세 (세계 → 카메라)
    <데이터셋>/sparse/0/points3D.bin   처음 가우시안 자리 — 메쉬 정점에서 고른 점과 그 색 (SfM 점 대신)
    <데이터셋>/gs_meta.json            사진 ↔ 키프레임 · 학습/검증 나눔 · 자세 · 내부 파라미터 (gs_compare.py 가 읽음)

검증 사진: gsplat 과 같은 규칙 — 이름 순서로 test-every 장마다 한 장(번호 % test-every == 0)은 학습에 쓰지 않는다.
"""
import argparse
import json
import os
import shutil
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import open3d as o3d

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..")); import s2c          # noqa: E402  한 단계 위의 공통 도구
sys.path.insert(0, HERE); import colmap_io                        # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("job", help="엔진을 돌린 작업 폴더 (input_map/ · build/ 가 있는 곳)")
    ap.add_argument("out", help="데이터셋을 쓸 폴더 (저장소 밖)")
    ap.add_argument("--scale", type=int, default=2, help="사진을 1/scale 로 줄임 (기본 2 → 960×720)")
    ap.add_argument("--init-points", type=int, default=400000, help="처음 점 개수 (메쉬 정점에서 고름)")
    ap.add_argument("--test-every", type=int, default=8, help="검증으로 떼어 둘 간격 — 학습 때 --test_every 와 같아야 함")
    ap.add_argument("--every", type=int, default=1, help="키프레임을 N 장마다 하나만 (짧은 시험용)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--threads", type=int, default=8)
    a = ap.parse_args()
    t0 = time.time(); job = os.path.abspath(os.path.expanduser(a.job)); out = os.path.abspath(os.path.expanduser(a.out))

    d = s2c.load(job); P = np.asarray(d["P_fix"], np.float64); ids = d["fr"]["ids"]; ks = list(range(0, len(ids), a.every))
    full_dir = os.path.join(d["mp"], "keyframes", "full")
    missing = [ids[k] for k in ks if not os.path.exists(os.path.join(full_dir, f"{ids[k]}.jpg"))]
    if missing:
        sys.exit(f"원래 크기 키프레임이 없음 ({len(missing)}장, 예: keyframes/full/{missing[0]}.jpg) — 엔진을 S2S_KEEP_FULL=0 없이 다시 돌릴 것")
    H0, W0 = cv2.imread(os.path.join(full_dir, f"{ids[ks[0]]}.jpg")).shape[:2]
    if W0 % a.scale or H0 % a.scale:
        sys.exit(f"{W0}×{H0} 은 {a.scale} 로 나누어 떨어지지 않음")
    W, H = W0 // a.scale, H0 // a.scale; ext = ".jpg" if a.scale == 1 else ".png"

    # 내부 파라미터: 프레임마다 아이폰이 적은 값 (원래 크기, 화소 가운데가 (0,0)). 없으면 엔진의 한 벌(깊이 크기)을 키워 씀
    Kf = np.asarray(d["Kfull"], np.float64)
    if Kf.shape != (len(ids), 4) or not np.isfinite(Kf).all() or (Kf[:, 0] <= 0).any():
        w, h, fx, fy, cx, cy = d["K"]; s = W0 / w
        Kf = np.tile([fx * s, fy * s, (cx + .5) * s - .5, (cy + .5) * s - .5], (len(ids), 1)); print("[gs_export] 프레임별 내부 파라미터가 없어 엔진의 한 벌을 씀")

    img_dir, sp_dir = os.path.join(out, "images"), os.path.join(out, "sparse", "0")
    os.makedirs(img_dir, exist_ok=True); os.makedirs(sp_dir, exist_ok=True)
    names = [f"kf_{k:05d}{ext}" for k in ks]
    stale = sorted(set(os.listdir(img_dir)) - set(names))
    if stale:
        sys.exit(f"{img_dir} 에 이번 설정과 다른 사진이 {len(stale)}장 있음 (예: {stale[0]}) — 빈 폴더에 내보낼 것")

    def write_image(i):
        src, dst = os.path.join(full_dir, f"{ids[ks[i]]}.jpg"), os.path.join(img_dir, names[i])
        if os.path.exists(dst):
            return
        if a.scale == 1:
            shutil.copyfile(src, dst); return
        im = cv2.imread(src, cv2.IMREAD_COLOR)
        assert im is not None and im.shape[:2] == (H0, W0), src
        cv2.imwrite(dst + ".tmp.png", cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA), [cv2.IMWRITE_PNG_COMPRESSION, 1]); os.replace(dst + ".tmp.png", dst)
    with ThreadPoolExecutor(a.threads) as ex:
        list(ex.map(write_image, range(len(ks))))

    cameras, images, frames = [], [], []
    for i, k in enumerate(ks):
        fx, fy, cx, cy = Kf[k]; q, t = colmap_io.c2w_to_colmap(P[k])
        cameras.append((i + 1, colmap_io.PINHOLE, W, H, [fx / a.scale, fy / a.scale, (cx + .5) / a.scale, (cy + .5) / a.scale]))
        images.append((i + 1, q, t, i + 1, names[i]))
        frames.append(dict(i=i, k=int(k), kid=int(ids[k]), name=names[i], split="val" if i % a.test_every == 0 else "train", t=float(d["t"][k]),
                           K_full=[float(x) for x in Kf[k]], c2w=P[k].tolist()))
    colmap_io.write_cameras_bin(os.path.join(sp_dir, "cameras.bin"), cameras)
    colmap_io.write_images_bin(os.path.join(sp_dir, "images.bin"), images)

    mesh = o3d.io.read_triangle_mesh(d["mesh"]); V = np.asarray(mesh.vertices); C = np.asarray(mesh.vertex_colors)
    if len(C) != len(V):
        C = np.full((len(V), 3), 0.5)
    ok = np.isfinite(V).all(1); V, C = V[ok], C[ok]
    sel = np.sort(np.random.default_rng(a.seed).permutation(len(V))[:a.init_points])
    colmap_io.write_points3d_bin(os.path.join(sp_dir, "points3D.bin"), V[sel], np.round(C[sel] * 255))

    # 쓴 것을 다시 읽어 자세가 그대로인지 확인
    back = colmap_io.read_images_bin(os.path.join(sp_dir, "images.bin"))
    err = max(float(np.abs(colmap_io.colmap_to_c2w(back[i + 1]["qvec"], back[i + 1]["tvec"]) - P[k]).max()) for i, k in enumerate(ks))
    assert err < 1e-6, f"자세 왕복 오차 {err}"
    cen = P[ks][:, :3, 3]; n_val = sum(f["split"] == "val" for f in frames)
    meta = dict(job=job, mesh=d["mesh"], scale=a.scale, size=[W, H], full_size=[W0, H0], test_every=a.test_every, every=a.every,
                n_images=len(ks), n_train=len(ks) - n_val, n_val=n_val, init_points=int(len(sel)), mesh_vertices=int(len(V)),
                pose="s2c.load 의 P_fix (엔진이 보정한 자세 = 메쉬를 만든 자세), 카메라 광학 → 맵 좌표",
                color="keyframes/full/<id>.jpg (엔진이 고른 영상 프레임)", world="엔진 맵 좌표 (Z 위, m) — build/mesh_raw.ply 와 같음",
                camera_bounds=[cen.min(0).tolist(), cen.max(0).tolist()], frames=frames)
    with open(os.path.join(out, "gs_meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False)
    print(f"[gs_export] 사진 {len(ks)}장 ({W}×{H}, 학습 {len(ks) - n_val} · 검증 {n_val}) · 처음 점 {len(sel):,}개 (메쉬 정점 {len(V):,}개 중) · 자세 왕복 오차 {err:.1e}")
    print(f"[gs_export] 카메라 자리 범위 x {cen[:, 0].min():.2f}~{cen[:, 0].max():.2f} · y {cen[:, 1].min():.2f}~{cen[:, 1].max():.2f} · z {cen[:, 2].min():.2f}~{cen[:, 2].max():.2f} m → {out} ({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    main()
