"""데이터셋의 points3D.bin 에 "어느 사진에서 보이는가"(track)를 붙인 새 데이터셋 — gsplat simple_trainer 의 --depth-loss 용.

gsplat 의 깊이 손실은 사진마다 그 사진에 보이는 점들의 카메라 z 를 깊이 정답으로 쓴다(SfM 의 track). gs_export.py 는 점의 자리 · 색만 쓰므로(track 없음)
그대로는 --depth-loss 를 켤 수 없다. 이 스크립트는 점 · 사진 · 자세는 그대로 두고 track 만 채운다.

    python gs_depth_tracks.py <데이터셋 폴더> <새 데이터셋 폴더> [--per-image 6000] [--cand 24000] [--tol 0.03] [--near 0.2]

사진마다: 화면 안 · near 밖의 점을 고르고(많으면 --cand 개만), 카메라에서 점으로 광선을 쏴 메쉬에 먼저 막히지 않는(--tol m 안) 것만 남긴다(많으면 --per-image 개만).
깊이 정답 = TSDF 메쉬 정점의 깊이다 — LiDAR 깊이 사진 원본이 아니다. 메쉬가 틀린 곳(가는 다리 · 얇은 등받이)은 틀린 채로 정답이 된다.
새 폴더: images(원래 폴더로의 링크) · sparse/0/cameras.bin · images.bin(복사) · points3D.bin(track 포함) · gs_meta.json(복사).
학습 전에 patch_depth_loss.py 로 gsplat 예제를 고칠 것(빈 화소에서 NaN). 돌려 본 결과는 README_3DGS.md 5절.
"""
import argparse
import json
import os
import shutil
import struct
import sys

import numpy as np
import open3d as o3d

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..")); import s2c          # noqa: E402  메쉬 광선(Scene) — 한 단계 위의 공통 도구
import colmap_io                                                  # noqa: E402


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("src"); ap.add_argument("dst")
    ap.add_argument("--per-image", type=int, default=6000, help="사진마다 남길 점 수의 위 한도"); ap.add_argument("--cand", type=int, default=24000, help="사진마다 광선을 쏴 볼 점 수의 위 한도")
    ap.add_argument("--tol", type=float, default=0.03, help="광선이 점보다 이만큼(m) 넘게 앞에서 막히면 가려진 점"); ap.add_argument("--near", type=float, default=0.2, help="카메라에서 이보다 가까운 점은 뺌 (학습의 near plane)")
    a = ap.parse_args(); src, dst = (os.path.abspath(os.path.expanduser(p)) for p in (a.src, a.dst))
    meta = json.load(open(f"{src}/gs_meta.json", encoding="utf-8")); (W, H), sc = meta["size"], meta["scale"]
    with open(f"{src}/sparse/0/points3D.bin", "rb") as f:
        N = struct.unpack("<Q", f.read(8))[0]; rec = np.frombuffer(f.read(), colmap_io._POINT)
    assert len(rec) == N and not rec["track"].any(), "track 이 없는(gs_export.py 가 쓴) points3D.bin 이어야 함"
    X = rec["xyz"].astype(np.float64); scene = s2c.scene_from_ply(meta["mesh"]); rng = np.random.default_rng(0); P, I, cnt, zs = [], [], [], []
    for f in meta["frames"]:
        T = np.array(f["c2w"], np.float64); R, t = T[:3, :3], T[:3, 3]; Xc = (X - t) @ R; z = Xc[:, 2]; fx, fy, cx, cy = f["K_full"]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = fx / sc * Xc[:, 0] / z + (cx + .5) / sc; v = fy / sc * Xc[:, 1] / z + (cy + .5) / sc
        idx = np.flatnonzero((z > a.near) & (u >= 1) & (u < W - 2) & (v >= 1) & (v < H - 2))
        if len(idx) > a.cand:
            idx = rng.choice(idx, a.cand, replace=False)
        d = X[idx] - t; dist = np.linalg.norm(d, axis=1); rays = np.hstack([np.repeat(t[None], len(idx), 0), d / dist[:, None]]).astype(np.float32)
        th = scene.sc.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy(); vis = idx[th >= dist - a.tol]
        if len(vis) > a.per_image:
            vis = rng.choice(vis, a.per_image, replace=False)
        P.append(vis); I.append(np.full(len(vis), f["i"] + 1, np.int64)); cnt.append((f["split"], len(vis), len(idx))); zs.append(z[vis])   # 사진 번호 = i + 1 (gs_export.py)
    pt, im = np.concatenate(P), np.concatenate(I); o = np.argsort(pt, kind="stable"); pt, im = pt[o], im[o]
    lo, hi = np.searchsorted(pt, np.arange(N)), np.searchsorted(pt, np.arange(N), side="right")

    os.makedirs(f"{dst}/sparse/0", exist_ok=True)
    if not os.path.lexists(f"{dst}/images"):
        os.symlink(f"{src}/images", f"{dst}/images")
    for n in ("cameras.bin", "images.bin"):
        shutil.copy(f"{src}/sparse/0/{n}", f"{dst}/sparse/0/{n}")
    shutil.copy(f"{src}/gs_meta.json", f"{dst}/gs_meta.json"); head = struct.Struct("<Q3d3BdQ")
    with open(f"{dst}/sparse/0/points3D.bin", "wb", buffering=1 << 22) as fo:      # COLMAP 형식: 점마다 머리 43 바이트 + track (사진 번호, 2D 점 번호) × 길이
        fo.write(struct.pack("<Q", N))
        for j in range(N):
            n = int(hi[j] - lo[j]); fo.write(head.pack(int(rec["id"][j]), *[float(x) for x in rec["xyz"][j]], *[int(c) for c in rec["rgb"][j]], float(rec["err"][j]), n))
            if n:
                tr = np.zeros((n, 2), "<u4"); tr[:, 0] = im[lo[j]:hi[j]]; fo.write(tr.tobytes())
    tr_n = np.array([c[1] for c in cnt if c[0] == "train"]); cand = np.array([c[2] for c in cnt]); zz = np.concatenate(zs)
    print(f"[tracks] {src} -> {dst}: 점 {N:,} · 사진 {len(cnt)} (학습 {len(tr_n)}) · 사진마다 보이는 점 최소 {tr_n.min()} · 가운데 {int(np.median(tr_n))} · 최대 {tr_n.max()} (후보 가운데 {int(np.median(cand))}) · "
          f"track 이 하나라도 있는 점 {100 * float((hi > lo).mean()):.1f}% · 모두 {len(pt):,} 쌍 · 깊이 가운데 {np.median(zz):.2f} m (5% {np.percentile(zz, 5):.2f} · 95% {np.percentile(zz, 95):.2f})")
    assert tr_n.min() > 0, "보이는 점이 없는 학습 사진이 있음 — gsplat 이 그 사진에서 멈춘다"


if __name__ == "__main__":
    main()
