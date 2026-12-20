"""gsplat v1.5.3 examples/simple_trainer.py 의 깊이 손실(--depth-loss)을 빈 화소에 안전하게 고친다. 여러 번 돌려도 한 번만 적용하고, 원본은 <파일>.orig 로 남긴다.

    python patch_depth_loss.py <gsplat>/examples/simple_trainer.py

원래 코드: disp = where(depth > 0, 1 / depth, 0). 가우시안이 하나도 안 그려진 빈 화소는 깊이가 0 이라 1/0 의 기울기가 NaN 이 되고,
빈 화소와 섞여 보간된 깊이는 0 에 가까워 disparity 가 터진다. A404 에서 70 걸음 만에 loss 가 NaN 이 되고 500 걸음의 가우시안 옮기기에서 죽었다(12/21).
고친 것: 표본 자리에서 불투명도도 같이 보간해 0.9 이하(빈 화소에 닿은 표본)와 깊이가 near plane 의 절반 이하인 표본을 뺀다.
--depth-loss 를 안 쓰는 학습에는 영향이 없다.
"""
import sys

OLD = """                disp = torch.where(depths > 0.0, 1.0 / depths, torch.zeros_like(depths))
                disp_gt = 1.0 / depths_gt  # [1, M]
                depthloss = F.l1_loss(disp, disp_gt) * self.scene_scale
"""
NEW = """                # local patch (12/21): drop samples that touch empty pixels (alpha ~ 0, depth 0). The stock code takes
                # 1/depth there: the gradient is NaN at exactly 0, and a depth blended with empty pixels is near 0.
                alpha_s = F.grid_sample(alphas.permute(0, 3, 1, 2), grid, align_corners=True).squeeze(3).squeeze(1)  # [1, M]
                ok = (alpha_s > 0.9) & (depths > 0.5 * cfg.near_plane)
                if ok.any():
                    depthloss = F.l1_loss(1.0 / depths[ok], 1.0 / depths_gt[ok]) * self.scene_scale
                else:
                    depthloss = depths.sum() * 0.0
"""


def main():
    p = sys.argv[1]; s = open(p, encoding="utf-8").read()
    if "local patch (12/21)" in s:
        print("already patched:", p); return
    assert s.count(OLD) == 1, "깊이 손실 줄을 못 찾음 — gsplat 판이 다른가 (v1.5.3 에서 확인한 패치)"
    assert "renders, alphas, info = self.rasterize_splats(" in s, "alphas 변수를 못 찾음"
    open(p + ".orig", "w", encoding="utf-8").write(s); open(p, "w", encoding="utf-8").write(s.replace(OLD, NEW)); print("patched:", p)


if __name__ == "__main__":
    main()
