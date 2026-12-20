"""[사진 | 메쉬 | 3DGS] 비교 그림과 검증 뷰 PSNR.

같은 카메라(엔진 자세 · 그 프레임의 내부 파라미터)에서 TSDF 메쉬(build/mesh_raw.ply, 정점 색)와 학습한 3DGS 를 그려 실제 사진 옆에 놓고,
사진과의 PSNR · SSIM 을 뷰마다 잰다. 검증 뷰 = 학습에 쓰지 않은 사진(gs_export.py 가 gs_meta.json 에 적어 둔 split).

    python gs_compare.py <데이터셋 폴더> <학습 결과 폴더> <출력 폴더> [--step 30000] [--split val] [--views 0,8,16] [--panel 640]

    --step    몇 걸음째 체크포인트인지 (ckpts/ckpt_<step-1>_rank0.pt). 안 주면 가장 뒤의 것
    --views   그림으로 남길 키프레임 번호(kf_XXXXX 의 숫자)들 — 원래 크기 PNG 와 한 장으로 붙인 sheet.png. 안 주면 split 의 모든 뷰를 --panel 폭 JPEG 으로
만드는 것: <출력>/psnr_<split>.csv · metrics.json · cmp/cmp_kXXXXX.jpg  (--views 를 주면 psnr_views.csv · metrics_views.json · cmp/cmp_kXXXXX.png · sheet.png)
PSNR 은 뷰마다 10·log10(1/MSE) (화소값 0~1) 를 구해 평균 — gsplat simple_trainer 의 검증과 같은 셈. 메쉬는 면이 없는 화소가 흰색인 채로 잰다(hit = 면이 있는 화소 비율).
psnr_cc_* 는 그림의 색을 그 사진에 선형 변환 하나(3×4)로 맞춘 뒤의 PSNR — 사진마다 다른 노출 · 화이트밸런스를 빼고 견주는 값(메쉬 · 3DGS 에 같은 식).
lpips_* 는 LPIPS(alex, 낮을수록 사진과 닮음), sharp_* 는 밝기 기울기 크기의 평균을 사진의 것으로 나눈 값(1 = 사진만큼 또렷함, 작을수록 뿌옇다).
--refine-pose N: 뷰마다 가우시안은 그대로 두고 카메라 자세만 N 걸음 사진에 맞춘 뒤 한 번 더 잰다(*_ref 열, 옮긴 거리 ref_move_cm · 돌린 각 ref_turn_deg).
    학습 때 자세를 같이 맞춘(--pose-opt) 결과는 장면이 조금 움직여 있어, 엔진 자세 그대로인 검증 사진과는 어긋난 채로 재진다 — 그 어긋남을 빼고 보는 값.
    이 옵션을 주면 그림의 메쉬 · 3DGS 칸도 맞춘 자세에서 그린다(라벨에 pose aligned).
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import sys
import time

import cv2
import numpy as np
import torch
from gsplat import rasterization
from torchmetrics.functional.image import structural_similarity_index_measure as ssim_fn
from torchmetrics.image.lpip import LearnedPerceptualImagePatchSimilarity

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..")); import s2c          # noqa: E402  메쉬 그리기(Scene) — 한 단계 위의 공통 도구


def load_splats(result, step=None):
    cks = sorted(glob.glob(os.path.join(result, "ckpts", "ckpt_*_rank0.pt")), key=lambda p: int(os.path.basename(p).split("_")[1]))
    if not cks:
        sys.exit(f"체크포인트가 없음: {result}/ckpts")
    path = cks[-1] if step is None else os.path.join(result, "ckpts", f"ckpt_{step - 1}_rank0.pt")
    ck = torch.load(path, map_location="cuda", weights_only=True); S = ck["splats"]
    deg = int(round(math.sqrt(S["shN"].shape[1] + 1))) - 1
    return S, int(ck["step"]) + 1, deg, path


def trained_near_plane(result, default=0.01):
    """학습 때 쓴 near plane (<결과>/cfg.yml 의 near_plane) — 그릴 때도 같은 값을 써야 학습 때 본 것과 같은 그림이 나온다"""
    try:
        m = re.search(r"^near_plane:\s*([0-9.eE+-]+)\s*$", open(os.path.join(result, "cfg.yml"), encoding="utf-8").read(), re.M)
        return float(m.group(1)) if m else default
    except OSError:
        return default


@torch.no_grad()
def render_gs(S, deg, c2w, K, W, H, near=0.01):
    """K = (fx, fy, cx, cy) — 그릴 크기의 COLMAP 식(화소 가운데 0.5) → (H, W, 3) 0~1"""
    view = torch.linalg.inv(torch.as_tensor(c2w, dtype=torch.float32, device="cuda"))[None]
    Km = torch.tensor([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1]], dtype=torch.float32, device="cuda")[None]
    img, _, _ = rasterization(S["means"], S["quats"], torch.exp(S["scales"]), torch.sigmoid(S["opacities"]), torch.cat([S["sh0"], S["shN"]], 1),
                              view, Km, W, H, sh_degree=deg, near_plane=near, far_plane=1e10)
    return img[0].clamp(0, 1)


def psnr(a, b):
    return float(-10 * torch.log10(torch.mean((a - b) ** 2).clamp_min(1e-10)))


def ssim(a, b):
    return float(ssim_fn(a.permute(2, 0, 1)[None], b.permute(2, 0, 1)[None], data_range=1.0))


def color_match(img, ref, mask=None):
    """img 의 색을 ref(사진)에 맞추는 한 장짜리 선형 변환(RGB → RGB, 3×4)을 최소제곱으로 구해 입힌 그림.
    사진마다 노출 · 화이트밸런스가 달라서 생기는 차이를 빼고 견주려는 것 — 메쉬와 3DGS 에 똑같이 쓴다. mask 가 있으면 그 화소로만 맞추고 그 화소만 바꾼다"""
    x = img.reshape(-1, 3); y = ref.reshape(-1, 3); m = torch.ones(len(x), dtype=torch.bool, device=x.device) if mask is None else mask.reshape(-1)
    if int(m.sum()) < 100:
        return img
    X = torch.cat([x[m], torch.ones(int(m.sum()), 1, device=x.device)], 1).double(); Y = y[m].double()
    A = torch.linalg.solve(X.T @ X + 1e-6 * torch.eye(4, device=x.device, dtype=torch.float64), X.T @ Y)
    out = x.clone(); out[m] = (X @ A).clamp(0, 1).float()
    return out.reshape(img.shape)


def sharpness(img, photo, mask=None):
    """그림이 사진만큼 또렷한가 — 밝기 기울기(Sobel) 크기의 평균을 사진의 것으로 나눈 값. 1 = 사진만큼, 작을수록 뿌옇다. mask 가 있으면 그 화소에서만"""
    def g(x):
        y = (x * torch.tensor([0.299, 0.587, 0.114], device=x.device)).sum(-1)[None, None]
        kx = torch.tensor([[-1., 0, 1], [-2, 0, 2], [-1, 0, 1]], device=x.device)[None, None] / 8
        return torch.hypot(torch.nn.functional.conv2d(y, kx, padding=1), torch.nn.functional.conv2d(y, kx.transpose(2, 3), padding=1))[0, 0]
    a, b = g(img), g(photo)
    if mask is not None:
        m = -torch.nn.functional.max_pool2d(-mask[None, None].float(), 7, 1, 3)[0, 0] > 0.5           # 면이 없는 곳과의 경계는 빼고
        if int(m.sum()) < 100:
            return float("nan")
        a, b = a[m], b[m]
    return float(a.mean() / b.mean().clamp_min(1e-8))


def refine_pose(S, deg, c2w, K, W, H, photo, near, steps):
    """가우시안은 그대로 두고 이 사진의 카메라 자세만 조금 움직여 사진에 맞춘다 → (맞춘 c2w, 옮긴 거리 cm, 돌린 각 °).
    엔진 자세가 사진과 얼마나 어긋나 있는지 재는 용도 — 한 걸음에 많아야 1 mm · 0.017°, 뒤로 갈수록 작게"""
    T = torch.as_tensor(c2w, dtype=torch.float32, device="cuda"); Km = torch.tensor([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1]], dtype=torch.float32, device="cuda")[None]
    d = torch.zeros(6, device="cuda", requires_grad=True); opt = torch.optim.Adam([d], lr=1.0); best = (float("inf"), torch.eye(4, device="cuda"))
    P = (S["means"], S["quats"], torch.exp(S["scales"]), torch.sigmoid(S["opacities"]), torch.cat([S["sh0"], S["shN"]], 1))
    with torch.enable_grad():
        for i in range(steps + 1):
            w = d[3:] * 3e-4; z = torch.zeros((), device="cuda")
            R = torch.linalg.matrix_exp(torch.stack([torch.stack([z, -w[2], w[1]]), torch.stack([w[2], z, -w[0]]), torch.stack([-w[1], w[0], z])]))
            D = torch.cat([torch.cat([R, (d[:3] * 1e-3)[:, None]], 1), torch.tensor([[0., 0, 0, 1]], device="cuda")], 0)
            img, _, _ = rasterization(*P, torch.linalg.inv(T @ D)[None], Km, W, H, sh_degree=deg, near_plane=near, far_plane=1e10, packed=False)
            loss = (img[0] - photo).abs().mean()
            if float(loss) < best[0]:
                best = (float(loss), D.detach().clone())
            if i == steps:
                break
            opt.param_groups[0]["lr"] = 0.1 + 0.9 * 0.5 * (1 + math.cos(math.pi * i / steps)); opt.zero_grad(); loss.backward(); opt.step()
    D = best[1]; ang = math.degrees(math.acos(max(-1.0, min(1.0, (float(torch.trace(D[:3, :3])) - 1) / 2))))
    return (T @ D).double().cpu().numpy(), 100 * float(D[:3, 3].norm()), ang


def label(img, text, scale):
    img = np.ascontiguousarray(img); th = max(1, round(2 * scale)); (tw, tH), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, th)
    cv2.rectangle(img, (0, 0), (tw + 16, tH + 18), (0, 0, 0), -1); cv2.putText(img, text, (8, tH + 8), cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), th, cv2.LINE_AA)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset"); ap.add_argument("result"); ap.add_argument("out")
    ap.add_argument("--step", type=int); ap.add_argument("--split", default="val", choices=["val", "train", "all"])
    ap.add_argument("--views", help="키프레임 번호들 (쉼표). 주면 이 뷰만 원래 크기 PNG 로"); ap.add_argument("--panel", type=int, default=640, help="--views 가 없을 때 칸 하나의 폭")
    ap.add_argument("--mesh", help="메쉬 ply (기본: gs_meta.json 의 mesh = build/mesh_raw.ply)")
    ap.add_argument("--near", type=float, help="3DGS 를 그릴 near plane (m). 기본: 학습 때 쓴 값 (<결과>/cfg.yml)")
    ap.add_argument("--refine-pose", type=int, default=0, metavar="N", help="뷰마다 카메라 자세만 N 걸음 사진에 맞춘 뒤에도 잼 (*_ref 열 · 옮긴 거리 · 각). 0 = 안 함")
    ap.add_argument("--limit", type=int, default=0, help="고른 뷰 가운데 고르게 N 장만 (빠른 확인용). 0 = 모두")
    a = ap.parse_args()
    t0 = time.time(); ds = os.path.abspath(os.path.expanduser(a.dataset)); out = os.path.abspath(os.path.expanduser(a.out)); result = os.path.abspath(os.path.expanduser(a.result))
    meta = json.load(open(os.path.join(ds, "gs_meta.json"), encoding="utf-8")); (W, H), (W0, H0), sc = meta["size"], meta["full_size"], meta["scale"]
    S, step, deg, ckpt = load_splats(result, a.step); near = a.near if a.near is not None else trained_near_plane(result)
    scene = s2c.scene_from_ply(a.mesh or meta["mesh"])
    frames = meta["frames"]
    if a.views:
        want = [int(x) for x in a.views.split(",")]; by_k = {f["k"]: f for f in frames}
        miss = [k for k in want if k not in by_k]
        if miss:
            sys.exit(f"데이터셋에 없는 키프레임: {miss}")
        sel = [by_k[k] for k in want]; tag = "views"
    else:
        sel = [f for f in frames if a.split == "all" or f["split"] == a.split]; tag = a.split
    if a.limit and len(sel) > a.limit:
        sel = [sel[int(round(j))] for j in np.linspace(0, len(sel) - 1, a.limit)]
    lpips_fn = LearnedPerceptualImagePatchSimilarity(net_type="alex", normalize=True).cuda()          # gsplat simple_trainer 의 검증과 같은 LPIPS
    def lp(x, y):
        with torch.no_grad():
            return float(lpips_fn(x.permute(2, 0, 1)[None].clamp(0, 1), y.permute(2, 0, 1)[None]))
    os.makedirs(os.path.join(out, "cmp"), exist_ok=True)
    pw = W if a.views else min(a.panel, W); ph = round(H * pw / W); fs = pw / 900.0; rows, sheet = [], []
    for f in sel:
        photo8 = cv2.imread(os.path.join(ds, "images", f["name"]), cv2.IMREAD_COLOR)[:, :, ::-1]
        assert photo8.shape[:2] == (H, W), f["name"]
        fx, fy, cx, cy = f["K_full"]; c2w = np.array(f["c2w"])
        gs = render_gs(S, deg, c2w, (fx / sc, fy / sc, (cx + .5) / sc, (cy + .5) / sc), W, H, near)
        mesh8, hit, _ = scene.view(c2w, (W0, H0, fx, fy, cx, cy), (W, H))          # 엔진 식 내부 파라미터(원래 크기) · 그릴 크기
        photo = torch.from_numpy(np.ascontiguousarray(photo8)).cuda().float() / 255; mesh = torch.from_numpy(mesh8).cuda().float() / 255
        r = dict(i=f["i"], k=f["k"], kid=f["kid"], name=f["name"], split=f["split"], psnr_gs=psnr(gs, photo), ssim_gs=ssim(gs, photo),
                 psnr_mesh=psnr(mesh, photo), ssim_mesh=ssim(mesh, photo), mesh_hit_pct=100 * float(hit.mean()),
                 psnr_cc_gs=psnr(color_match(gs, photo), photo), psnr_cc_mesh=psnr(color_match(mesh, photo, torch.from_numpy(hit).cuda()), photo),
                 lpips_gs=lp(gs, photo), lpips_mesh=lp(mesh, photo), sharp_gs=sharpness(gs, photo), sharp_mesh=sharpness(mesh, photo, torch.from_numpy(hit).cuda()))
        if a.refine_pose:
            T2, dpos, drot = refine_pose(S, deg, c2w, (fx / sc, fy / sc, (cx + .5) / sc, (cy + .5) / sc), W, H, photo, near, a.refine_pose)
            gs2 = render_gs(S, deg, T2, (fx / sc, fy / sc, (cx + .5) / sc, (cy + .5) / sc), W, H, near); m2_8, hit2, _ = scene.view(T2, (W0, H0, fx, fy, cx, cy), (W, H)); m2 = torch.from_numpy(m2_8).cuda().float() / 255
            r.update(psnr_gs_ref=psnr(gs2, photo), ssim_gs_ref=ssim(gs2, photo), lpips_gs_ref=lp(gs2, photo), psnr_mesh_ref=psnr(m2, photo), ref_move_cm=dpos, ref_turn_deg=drot)
        rows.append(r)
        if a.refine_pose:                                      # 자세를 맞췄으면 그림도 맞춘 자세에서 그린 것으로 (메쉬 · 3DGS 둘 다 같은 카메라) — 라벨에 aligned
            gs8 = (gs2 * 255).round().byte().cpu().numpy()
            cells = [(photo8, f"Photo  kf {f['k']} ({f['split']})"), (m2_8, f"TSDF mesh  {r['psnr_mesh_ref']:.1f} dB"), (gs8, f"3DGS  {r['psnr_gs_ref']:.1f} dB  (pose aligned)")]
        else:
            gs8 = (gs * 255).round().byte().cpu().numpy()
            cells = [(photo8, f"Photo  kf {f['k']} ({f['split']})"), (mesh8, f"TSDF mesh  {r['psnr_mesh']:.1f} dB"), (gs8, f"3DGS  {r['psnr_gs']:.1f} dB")]
        cells = [label(im if pw == W else cv2.resize(im, (pw, ph), interpolation=cv2.INTER_AREA), s, fs) for im, s in cells]
        gap = np.full((ph, max(2, pw // 160), 3), 255, np.uint8); fig = np.hstack([cells[0], gap, cells[1], gap, cells[2]])
        cv2.imwrite(os.path.join(out, "cmp", f"cmp_k{f['k']:05d}." + ("png" if a.views else "jpg")), fig[:, :, ::-1], [] if a.views else [cv2.IMWRITE_JPEG_QUALITY, 92])
        if a.views:
            sheet.append(fig)
    if sheet:
        gap = np.full((max(2, pw // 160), sheet[0].shape[1], 3), 255, np.uint8); parts = []
        for s_ in sheet:
            parts += [s_, gap]
        cv2.imwrite(os.path.join(out, "sheet.png"), np.vstack(parts[:-1])[:, :, ::-1])

    keys = ["psnr_gs", "ssim_gs", "psnr_cc_gs", "psnr_mesh", "ssim_mesh", "psnr_cc_mesh", "mesh_hit_pct", "lpips_gs", "lpips_mesh", "sharp_gs", "sharp_mesh"]
    if a.refine_pose:
        keys += ["psnr_gs_ref", "ssim_gs_ref", "lpips_gs_ref", "psnr_mesh_ref", "ref_move_cm", "ref_turn_deg"]
    with open(os.path.join(out, f"psnr_{tag}.csv"), "w", newline="", encoding="utf-8") as fo:
        w = csv.DictWriter(fo, fieldnames=["i", "k", "kid", "name", "split"] + keys); w.writeheader()
        for r in rows:
            w.writerow({**r, **{q: round(r[q], 4) for q in keys}})
    mean = {q: float(np.nanmean([r[q] for r in rows])) for q in keys}
    summ = dict(split=tag, n_views=len(rows), step=step, sh_degree=deg, num_gaussians=int(len(S["means"])), size=[W, H], near_plane=near, ckpt=ckpt, mesh=a.mesh or meta["mesh"], mean=mean,
                psnr_gs_median=float(np.median([r["psnr_gs"] for r in rows])), psnr_gs_min=min(r["psnr_gs"] for r in rows), psnr_gs_max=max(r["psnr_gs"] for r in rows),
                gs_below_15db=int(sum(r["psnr_gs"] < 15 for r in rows)), gs_better_views=int(sum(r["psnr_gs"] > r["psnr_mesh"] for r in rows)))
    st = os.path.join(os.path.dirname(os.path.dirname(ckpt)), "stats", f"val_step{step - 1:04d}.json")
    if os.path.exists(st):
        summ["trainer_val_stats"] = json.load(open(st))                    # gsplat 이 학습 끝에 스스로 잰 값 (같은 검증 뷰) — 서로 맞는지 볼 것
    with open(os.path.join(out, "metrics.json" if not a.views else "metrics_views.json"), "w", encoding="utf-8") as fo:
        json.dump(summ, fo, ensure_ascii=False, indent=1)
    print(f"[gs_compare] {tag} 뷰 {len(rows)}장 · step {step} · 가우시안 {len(S['means']):,}개 · {W}×{H} ({time.time() - t0:.0f} s)")
    print(f"| | PSNR (dB) | 색 맞춘 뒤 PSNR (dB) | SSIM |\n|---|---|---|---|\n| TSDF 메쉬 | {mean['psnr_mesh']:.2f} | {mean['psnr_cc_mesh']:.2f} | {mean['ssim_mesh']:.3f} |\n"
          f"| 3DGS | {mean['psnr_gs']:.2f} | {mean['psnr_cc_gs']:.2f} | {mean['ssim_gs']:.3f} |")
    tv = summ.get("trainer_val_stats", {})
    print(f"3DGS 가 메쉬보다 높은 뷰 {summ['gs_better_views']}/{len(rows)} · 3DGS 15 dB 미만 {summ['gs_below_15db']}장 · 중앙값 {summ['psnr_gs_median']:.2f} dB · 메쉬에 면이 있는 화소 평균 {mean['mesh_hit_pct']:.1f}% · near {near} m"
          + (f" · gsplat 이 잰 검증 PSNR {tv['psnr']:.2f}" if "psnr" in tv else "") + (f" (색 보정 뒤 {tv['cc_psnr']:.2f})" if "cc_psnr" in tv else ""))
    print(f"LPIPS(낮을수록 좋음) 메쉬 {mean['lpips_mesh']:.3f} · 3DGS {mean['lpips_gs']:.3f} · 또렷함(사진 = 1) 메쉬 {mean['sharp_mesh']:.2f} · 3DGS {mean['sharp_gs']:.2f}")
    if a.refine_pose:
        mv = [r["ref_move_cm"] for r in rows]; tn = [r["ref_turn_deg"] for r in rows]
        print(f"자세만 {a.refine_pose} 걸음 맞춘 뒤: 3DGS PSNR {mean['psnr_gs_ref']:.2f} · SSIM {mean['ssim_gs_ref']:.3f} · LPIPS {mean['lpips_gs_ref']:.3f} · 메쉬 PSNR {mean['psnr_mesh_ref']:.2f} "
              f"· 옮긴 거리 가운데값 {np.median(mv):.2f} cm (90 % {np.percentile(mv, 90):.2f}) · 돌린 각 가운데값 {np.median(tn):.3f}° (90 % {np.percentile(tn, 90):.3f})")


if __name__ == "__main__":
    main()
