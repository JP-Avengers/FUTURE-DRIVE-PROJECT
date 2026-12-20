"""촬영 경로에서 벗어난 시점의 그림 + 길쭉한 가우시안의 비율 — 학습 결과 여럿을 메쉬와 나란히.

검증 사진은 촬영 경로 위의 장이라, 경로에서 벗어난 시점이 어떻게 보이는지는 gs_compare.py 의 수치에 안 잡힌다. 고른 키프레임의 카메라를 옮기고 돌려 그린다
(견줄 사진이 없는 시점이라 PSNR 은 없다 — 눈으로 보는 그림).

    python gs_offpath.py <데이터셋 폴더> <출력 앞머리> <이름=학습 결과 폴더> [<이름=학습 결과 폴더> …] [--kfs 648,1056]

<출력 앞머리>_kf<번호>.jpg : 행 = 경로 위 · 오른쪽 0.6 m + 왼쪽 25° · 아래 0.7 m · 앞 0.8 m + 오른쪽 40°, 열 = 메쉬 · 결과들. 이름은 그림 라벨이라 영문으로.
찍는 숫자: 불투명도 0.05 넘는 가우시안 가운데 긴 축 ÷ 가운데 축이 5 · 10 · 20 을 넘는 비율, 비 > 10 이면서 길이(3σ 양쪽)가 20 cm 넘는 것의 수.
"""
import argparse
import json
import math
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..")); import s2c          # noqa: E402
from gs_compare import load_splats, trained_near_plane, render_gs, label   # noqa: E402

MOVES = (("on the capture path", {}), ("0.6 m right, 25 deg left", dict(dx=0.6, yaw=-25)), ("lowered 0.7 m", dict(dy=0.7)), ("0.8 m forward, 40 deg right", dict(dz=0.8, yaw=40)))


def moved(c0, dx=0.0, dy=0.0, dz=0.0, yaw=0.0):
    """카메라 좌표(x 오른쪽 · y 아래 · z 앞)로 옮기고 y 축 둘레로 돌린 자세"""
    c = c0.copy(); c[:3, 3] += dx * c0[:3, 0] + dy * c0[:3, 1] + dz * c0[:3, 2]; t = math.radians(yaw)
    c[:3, :3] = c0[:3, :3] @ np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]]); return c


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("dataset"); ap.add_argument("out"); ap.add_argument("runs", nargs="+", metavar="이름=결과")
    ap.add_argument("--kfs", default="648,1056", help="키프레임 번호들 (쉼표). 없는 번호는 가장 가까운 것으로")
    a = ap.parse_args(); ds = os.path.expanduser(a.dataset); M = {}
    for r in a.runs:
        name, res = r.split("=", 1); res = os.path.expanduser(res)
        if not any(n.endswith(".pt") for n in (os.listdir(f"{res}/ckpts") if os.path.isdir(f"{res}/ckpts") else [])):
            print(f"skip {res} (체크포인트 없음)"); continue
        S, _, deg, _ = load_splats(res); s = torch.exp(S["scales"]).sort(1, descending=True).values; m = torch.sigmoid(S["opacities"]) > 0.05; q = (s[:, 0] / s[:, 1])[m]; L = s[:, 0][m]
        print(f"{os.path.basename(res.rstrip('/')):26s} 불투명도>0.05 {int(m.sum()):,} · 긴/가운데 비 가운데값 {float(q.median()):.1f} · 비>5 {100 * float((q > 5).float().mean()):.1f}% · 비>10 {100 * float((q > 10).float().mean()):.1f}% · "
              f"비>20 {100 * float((q > 20).float().mean()):.1f}% · 비>10 이고 20 cm 넘는 것 {int(((q > 10) & (6 * L > 0.2)).sum()):,}")
        M[name] = (S, deg, trained_near_plane(res))
    meta = json.load(open(f"{ds}/gs_meta.json", encoding="utf-8")); (W, H), (Wf, Hf), sc = meta["size"], meta["full_size"], meta["scale"]; scene = s2c.scene_from_ply(meta["mesh"])
    for kf in [int(x) for x in a.kfs.split(",")]:
        f = min(meta["frames"], key=lambda x: abs(x["k"] - kf)); c0 = np.array(f["c2w"], np.float64); fx, fy, cx, cy = f["K_full"]; rows = []
        for i, (name, mv) in enumerate(MOVES):
            c = moved(c0, **mv); m, _, _ = scene.view(c, (Wf, Hf, fx, fy, cx, cy), (W, H)); cells = [label(m, "TSDF mesh | " + (f"kf {f['k']} " if i == 0 else "") + name, 0.8)]
            for vn, (S, deg, near) in M.items():
                g = (render_gs(S, deg, c, (fx / sc, fy / sc, (cx + .5) / sc, (cy + .5) / sc), W, H, near) * 255).round().byte().cpu().numpy(); cells.append(label(g, "3DGS " + vn, 0.8))
            rows.append(np.hstack(cells))
        out = f"{os.path.expanduser(a.out)}_kf{f['k']:05d}.jpg"; cv2.imwrite(out, np.vstack(rows)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85]); print("wrote", out)


if __name__ == "__main__":
    main()
