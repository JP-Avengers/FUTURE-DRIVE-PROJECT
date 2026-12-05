# 60회 결과 요약 — results.csv, results.csv, results.csv

- 생성: 2026-12-06T02:55:13+09:00 · `eval/analyze_runs.py` · 스키마 v0
- 행 수: 60 · repo_rev: `dd59e1a27704a005b612e21b3090673605a4b741` · 방법: nav2, xmobility_ft, xmobility_zeroshot · 비교 기준: nav2
- 단위: 이탈(cte) m · 랩 s(시뮬). 이탈은 기준선(eval/routes)까지 거리, 판정은 수행계획서 2.4(완주 · 이탈 2.0 m · 충돌 없음 · 10 s 넘는 정지 없음 · 목표 1.0 m · 거리 80 %).
- **N 이 작아 구간이 넓습니다.** 예: 성공률 구간 폭 — 전체 방법별 nav2 N 12 → ±0.12 · xmobility_ft N 24 → ±0.17 · xmobility_zeroshot N 24 → ±0.18. 시나리오 칸은 N 이 더 작아 더 넓습니다. p 값은 칸마다 따로 낸 값(다중 비교 보정 없음)이고, 짝 n 개 부호 검정의 가장 작은 p 는 2 · 0.5ⁿ 입니다.

## 1. 방법별 전체

| 방법 | N | 통과 | 성공률 | 95 % 구간(Wilson) | max_cte 평균 | 중앙 | 최대 | 개입/회 | 충돌 회 | 장애물 최소 거리 | 실패 사유(fail_reason) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nav2 | 12 | 12/12 | 1.00 | 0.76–1.00 | 1.19 | 1.25 | 1.90 | 0.00 | 0 | 0.67 | — |
| xmobility_ft | 24 | 17/24 | 0.71 | 0.51–0.85 | 1.03 | 0.91 | 2.03 | 0.29 | 0 | 0.47 | max_dev 7 |
| xmobility_zeroshot | 24 | 9/24 | 0.38 | 0.21–0.57 | 1.47 | 1.53 | 2.02 | 0.21 | 0 | 0.23 | goal 6 · long_stop 4 · max_dev 5 |

## 2. 방법 × 종류

| 방법 | 종류 | N | 통과 | 성공률 | 95 % 구간(Wilson) | max_cte 평균 | 중앙 | 최대 | 개입/회 | 충돌 회 | 장애물 최소 거리 | 실패 사유(fail_reason) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nav2 | curve | 1 | 1/1 | 1.00 | 0.21–1.00 | 0.46 | 0.46 | 0.46 | 0.00 | 0 | — | — |
| nav2 | lap | 2 | 2/2 | 1.00 | 0.34–1.00 | 1.07 | 1.07 | 1.21 | 0.00 | 0 | — | — |
| nav2 | obstacle | 8 | 8/8 | 1.00 | 0.68–1.00 | 1.43 | 1.44 | 1.90 | 0.00 | 0 | 0.67 | — |
| nav2 | straight | 1 | 1/1 | 1.00 | 0.21–1.00 | 0.24 | 0.24 | 0.24 | 0.00 | 0 | — | — |
| xmobility_ft | curve | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.11 | 0.11 | 0.12 | 0.00 | 0 | — | — |
| xmobility_ft | lap | 6 | 6/6 | 1.00 | 0.61–1.00 | 0.39 | 0.37 | 0.61 | 0.00 | 0 | — | — |
| xmobility_ft | obstacle | 12 | 5/12 | 0.42 | 0.19–0.68 | 1.81 | 2.00 | 2.03 | 0.58 | 0 | 0.47 | max_dev 7 |
| xmobility_ft | straight | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.09 | 0.09 | 0.10 | 0.00 | 0 | — | — |
| xmobility_zeroshot | curve | 3 | 3/3 | 1.00 | 0.44–1.00 | 1.14 | 1.14 | 1.15 | 0.00 | 0 | — | — |
| xmobility_zeroshot | lap | 6 | 2/6 | 0.33 | 0.10–0.70 | 1.75 | 1.77 | 2.01 | 0.33 | 0 | — | goal 1 · long_stop 1 · max_dev 2 |
| xmobility_zeroshot | obstacle | 12 | 1/12 | 0.08 | 0.01–0.35 | 1.73 | 1.68 | 2.02 | 0.25 | 0 | 0.23 | goal 5 · long_stop 3 · max_dev 3 |
| xmobility_zeroshot | straight | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.22 | 0.20 | 0.26 | 0.00 | 0 | — | — |

## 3. 방법 × 시나리오

| 방법 | 시나리오 | N | 통과 | 성공률 | 95 % 구간(Wilson) | max_cte 평균 | 중앙 | 최대 | 랩 평균(통과) | 랩 중앙(통과) | 개입/회 | 충돌 회 | 장애물 최소 거리 | 실패 사유(fail_reason) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nav2 | parking_r3_curve_se_ccw | 1 | 1/1 | 1.00 | 0.21–1.00 | 0.46 | 0.46 | 0.46 | 27.0 | 27.0 | 0.00 | 0 | — | — |
| nav2 | parking_r3_lap | 2 | 2/2 | 1.00 | 0.34–1.00 | 1.07 | 1.07 | 1.21 | 128.2 | 128.2 | 0.00 | 0 | — | — |
| nav2 | parking_r3_obs_cones | 2 | 2/2 | 1.00 | 0.34–1.00 | 1.23 | 1.23 | 1.25 | 130.2 | 130.2 | 0.00 | 0 | 0.67 | — |
| nav2 | parking_r3_obs_demo | 4 | 4/4 | 1.00 | 0.51–1.00 | 1.58 | 1.49 | 1.90 | 132.1 | 131.9 | 0.00 | 0 | 0.70 | — |
| nav2 | parking_r3_obs_slalom | 2 | 2/2 | 1.00 | 0.34–1.00 | 1.34 | 1.34 | 1.42 | 127.8 | 127.8 | 0.00 | 0 | 0.72 | — |
| nav2 | parking_r3_straight_south | 1 | 1/1 | 1.00 | 0.21–1.00 | 0.24 | 0.24 | 0.24 | 36.1 | 36.1 | 0.00 | 0 | — | — |
| xmobility_ft | parking_r3_curve_se_ccw | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.11 | 0.11 | 0.12 | 39.4 | 39.6 | 0.00 | 0 | — | — |
| xmobility_ft | parking_r3_lap | 6 | 6/6 | 1.00 | 0.61–1.00 | 0.39 | 0.37 | 0.61 | 161.5 | 161.3 | 0.00 | 0 | — | — |
| xmobility_ft | parking_r3_obs_cones | 3 | 3/3 | 1.00 | 0.44–1.00 | 1.23 | 1.22 | 1.25 | 160.3 | 160.7 | 0.00 | 0 | 0.69 | — |
| xmobility_ft | parking_r3_obs_demo | 6 | 2/6 | 0.33 | 0.10–0.70 | 1.99 | 2.01 | 2.03 | 163.6 | 163.6 | 0.67 | 0 | 0.47 | max_dev 4 |
| xmobility_ft | parking_r3_obs_slalom | 3 | 0/3 | 0.00 | 0.00–0.56 | 2.01 | 2.00 | 2.02 | — | — | 1.00 | 0 | 1.46 | max_dev 3 |
| xmobility_ft | parking_r3_straight_south | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.09 | 0.09 | 0.10 | 49.5 | 49.6 | 0.00 | 0 | — | — |
| xmobility_zeroshot | parking_r3_curve_se_ccw | 3 | 3/3 | 1.00 | 0.44–1.00 | 1.14 | 1.14 | 1.15 | 39.7 | 39.7 | 0.00 | 0 | — | — |
| xmobility_zeroshot | parking_r3_lap | 6 | 2/6 | 0.33 | 0.10–0.70 | 1.75 | 1.77 | 2.01 | 209.0 | 209.0 | 0.33 | 0 | — | goal 1 · long_stop 1 · max_dev 2 |
| xmobility_zeroshot | parking_r3_obs_cones | 3 | 1/3 | 0.33 | 0.06–0.79 | 1.47 | 1.47 | 1.49 | 208.4 | 208.4 | 0.00 | 0 | 0.30 | long_stop 2 |
| xmobility_zeroshot | parking_r3_obs_demo | 6 | 0/6 | 0.00 | 0.00–0.39 | 1.76 | 1.68 | 2.02 | — | — | 0.33 | 0 | 0.23 | goal 3 · long_stop 1 · max_dev 2 |
| xmobility_zeroshot | parking_r3_obs_slalom | 3 | 0/3 | 0.00 | 0.00–0.56 | 1.91 | 1.95 | 2.00 | — | — | 0.33 | 0 | 0.51 | goal 2 · max_dev 1 |
| xmobility_zeroshot | parking_r3_straight_south | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.22 | 0.20 | 0.26 | 53.2 | 53.3 | 0.00 | 0 | — | — |

## 4. 방법 × 시나리오 × 방향

| 방법 | 시나리오 | 방향 | N | 통과 | 성공률 | 95 % 구간(Wilson) | max_cte 평균 | 중앙 | 최대 | 랩 평균(통과) | 랩 중앙(통과) | 개입/회 | 충돌 회 | 장애물 최소 거리 | 실패 사유(fail_reason) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nav2 | parking_r3_curve_se_ccw | ccw | 1 | 1/1 | 1.00 | 0.21–1.00 | 0.46 | 0.46 | 0.46 | 27.0 | 27.0 | 0.00 | 0 | — | — |
| nav2 | parking_r3_lap | ccw | 1 | 1/1 | 1.00 | 0.21–1.00 | 0.93 | 0.93 | 0.93 | 130.4 | 130.4 | 0.00 | 0 | — | — |
| nav2 | parking_r3_lap | cw | 1 | 1/1 | 1.00 | 0.21–1.00 | 1.21 | 1.21 | 1.21 | 126.1 | 126.1 | 0.00 | 0 | — | — |
| nav2 | parking_r3_obs_cones | ccw | 2 | 2/2 | 1.00 | 0.34–1.00 | 1.23 | 1.23 | 1.25 | 130.2 | 130.2 | 0.00 | 0 | 0.67 | — |
| nav2 | parking_r3_obs_demo | ccw | 2 | 2/2 | 1.00 | 0.34–1.00 | 1.47 | 1.47 | 1.48 | 135.2 | 135.2 | 0.00 | 0 | 0.71 | — |
| nav2 | parking_r3_obs_demo | cw | 2 | 2/2 | 1.00 | 0.34–1.00 | 1.70 | 1.70 | 1.90 | 129.1 | 129.1 | 0.00 | 0 | 0.70 | — |
| nav2 | parking_r3_obs_slalom | cw | 2 | 2/2 | 1.00 | 0.34–1.00 | 1.34 | 1.34 | 1.42 | 127.8 | 127.8 | 0.00 | 0 | 0.72 | — |
| nav2 | parking_r3_straight_south | cw | 1 | 1/1 | 1.00 | 0.21–1.00 | 0.24 | 0.24 | 0.24 | 36.1 | 36.1 | 0.00 | 0 | — | — |
| xmobility_ft | parking_r3_curve_se_ccw | ccw | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.11 | 0.11 | 0.12 | 39.4 | 39.6 | 0.00 | 0 | — | — |
| xmobility_ft | parking_r3_lap | ccw | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.56 | 0.57 | 0.61 | 161.5 | 161.4 | 0.00 | 0 | — | — |
| xmobility_ft | parking_r3_lap | cw | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.22 | 0.22 | 0.24 | 161.6 | 161.2 | 0.00 | 0 | — | — |
| xmobility_ft | parking_r3_obs_cones | ccw | 3 | 3/3 | 1.00 | 0.44–1.00 | 1.23 | 1.22 | 1.25 | 160.3 | 160.7 | 0.00 | 0 | 0.69 | — |
| xmobility_ft | parking_r3_obs_demo | ccw | 3 | 2/3 | 0.67 | 0.21–0.94 | 1.97 | 1.98 | 2.02 | 163.6 | 163.6 | 0.33 | 0 | 0.47 | max_dev 1 |
| xmobility_ft | parking_r3_obs_demo | cw | 3 | 0/3 | 0.00 | 0.00–0.56 | 2.02 | 2.01 | 2.03 | — | — | 1.00 | 0 | 0.64 | max_dev 3 |
| xmobility_ft | parking_r3_obs_slalom | cw | 3 | 0/3 | 0.00 | 0.00–0.56 | 2.01 | 2.00 | 2.02 | — | — | 1.00 | 0 | 1.46 | max_dev 3 |
| xmobility_ft | parking_r3_straight_south | cw | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.09 | 0.09 | 0.10 | 49.5 | 49.6 | 0.00 | 0 | — | — |
| xmobility_zeroshot | parking_r3_curve_se_ccw | ccw | 3 | 3/3 | 1.00 | 0.44–1.00 | 1.14 | 1.14 | 1.15 | 39.7 | 39.7 | 0.00 | 0 | — | — |
| xmobility_zeroshot | parking_r3_lap | ccw | 3 | 2/3 | 0.67 | 0.21–0.94 | 1.51 | 1.51 | 1.54 | 209.0 | 209.0 | 0.00 | 0 | — | long_stop 1 |
| xmobility_zeroshot | parking_r3_lap | cw | 3 | 0/3 | 0.00 | 0.00–0.56 | 2.00 | 2.00 | 2.01 | — | — | 0.67 | 0 | — | goal 1 · max_dev 2 |
| xmobility_zeroshot | parking_r3_obs_cones | ccw | 3 | 1/3 | 0.33 | 0.06–0.79 | 1.47 | 1.47 | 1.49 | 208.4 | 208.4 | 0.00 | 0 | 0.30 | long_stop 2 |
| xmobility_zeroshot | parking_r3_obs_demo | ccw | 3 | 0/3 | 0.00 | 0.00–0.56 | 1.84 | 2.02 | 2.02 | — | — | 0.67 | 0 | 0.50 | long_stop 1 · max_dev 2 |
| xmobility_zeroshot | parking_r3_obs_demo | cw | 3 | 0/3 | 0.00 | 0.00–0.56 | 1.67 | 1.67 | 1.70 | — | — | 0.00 | 0 | 0.23 | goal 3 |
| xmobility_zeroshot | parking_r3_obs_slalom | cw | 3 | 0/3 | 0.00 | 0.00–0.56 | 1.91 | 1.95 | 2.00 | — | — | 0.33 | 0 | 0.51 | goal 2 · max_dev 1 |
| xmobility_zeroshot | parking_r3_straight_south | cw | 3 | 3/3 | 1.00 | 0.44–1.00 | 0.22 | 0.20 | 0.26 | 53.2 | 53.3 | 0.00 | 0 | — | — |

## 5. 기준별 실패 수 (한 회가 여러 기준에 걸릴 수 있음)

| 방법 | 종류 | N | completed | max_dev_ok | no_collision | no_long_stop | goal_reached | distance_ratio_ok |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nav2 | curve | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| nav2 | lap | 2 | 0 | 0 | 0 | 0 | 0 | 0 |
| nav2 | obstacle | 8 | 0 | 0 | 0 | 0 | 0 | 0 |
| nav2 | straight | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| xmobility_ft | curve | 3 | 0 | 0 | 0 | 0 | 0 | 0 |
| xmobility_ft | lap | 6 | 0 | 0 | 0 | 0 | 0 | 0 |
| xmobility_ft | obstacle | 12 | 7 | 7 | 0 | 0 | 7 | 7 |
| xmobility_ft | straight | 3 | 0 | 0 | 0 | 0 | 0 | 0 |
| xmobility_zeroshot | curve | 3 | 0 | 0 | 0 | 0 | 0 | 0 |
| xmobility_zeroshot | lap | 6 | 2 | 2 | 0 | 1 | 3 | 2 |
| xmobility_zeroshot | obstacle | 12 | 4 | 3 | 0 | 3 | 9 | 4 |
| xmobility_zeroshot | straight | 3 | 0 | 0 | 0 | 0 | 0 | 0 |
| nav2 | 전체 | 12 | 0 | 0 | 0 | 0 | 0 | 0 |
| xmobility_ft | 전체 | 24 | 7 | 7 | 0 | 0 | 7 | 7 |
| xmobility_zeroshot | 전체 | 24 | 6 | 5 | 0 | 4 | 12 | 6 |

## 6. 방법 비교 — 기준 nav2

### 6.1 짝 없이 — 성공률 차(방법 − 기준)

| 방법 | 범위 | 통과 | 기준 통과 | 차 | 95 % 구간(Newcombe) | Fisher p |
| --- | --- | --- | --- | --- | --- | --- |
| xmobility_ft | parking_r3_curve_se_ccw | 3/3 | 1/1 | 0.00 | -0.56–0.79 | 1.000 |
| xmobility_ft | parking_r3_lap | 6/6 | 2/2 | 0.00 | -0.39–0.66 | 1.000 |
| xmobility_ft | parking_r3_obs_cones | 3/3 | 2/2 | 0.00 | -0.56–0.66 | 1.000 |
| xmobility_ft | parking_r3_obs_demo | 2/6 | 4/4 | -0.67 | -0.90–-0.05 | 0.076 |
| xmobility_ft | parking_r3_obs_slalom | 0/3 | 2/2 | -1.00 | -1.00–-0.14 | 0.100 |
| xmobility_ft | parking_r3_straight_south | 3/3 | 1/1 | 0.00 | -0.56–0.79 | 1.000 |
| xmobility_ft | straight | 3/3 | 1/1 | 0.00 | -0.56–0.79 | 1.000 |
| xmobility_ft | curve | 3/3 | 1/1 | 0.00 | -0.56–0.79 | 1.000 |
| xmobility_ft | obstacle | 5/12 | 8/8 | -0.58 | -0.81–-0.17 | 0.015 |
| xmobility_ft | lap | 6/6 | 2/2 | 0.00 | -0.39–0.66 | 1.000 |
| xmobility_ft | 전체 | 17/24 | 12/12 | -0.29 | -0.49–-0.01 | 0.070 |
| xmobility_zeroshot | parking_r3_curve_se_ccw | 3/3 | 1/1 | 0.00 | -0.56–0.79 | 1.000 |
| xmobility_zeroshot | parking_r3_lap | 2/6 | 2/2 | -0.67 | -0.90–0.09 | 0.429 |
| xmobility_zeroshot | parking_r3_obs_cones | 1/3 | 2/2 | -0.67 | -0.94–0.14 | 0.400 |
| xmobility_zeroshot | parking_r3_obs_demo | 0/6 | 4/4 | -1.00 | -1.00–-0.37 | 0.005 |
| xmobility_zeroshot | parking_r3_obs_slalom | 0/3 | 2/2 | -1.00 | -1.00–-0.14 | 0.100 |
| xmobility_zeroshot | parking_r3_straight_south | 3/3 | 1/1 | 0.00 | -0.56–0.79 | 1.000 |
| xmobility_zeroshot | straight | 3/3 | 1/1 | 0.00 | -0.56–0.79 | 1.000 |
| xmobility_zeroshot | curve | 3/3 | 1/1 | 0.00 | -0.56–0.79 | 1.000 |
| xmobility_zeroshot | obstacle | 1/12 | 8/8 | -0.92 | -0.99–-0.49 | <0.001 |
| xmobility_zeroshot | lap | 2/6 | 2/2 | -0.67 | -0.90–0.09 | 0.429 |
| xmobility_zeroshot | 전체 | 9/24 | 12/12 | -0.62 | -0.79–-0.31 | <0.001 |

### 6.2 짝 비교 — 같은 scenario · direction · seed, 차 = 방법 − 기준(음수면 방법이 이탈이 작거나 빠름)

| 방법 | 범위 | 짝 | 둘 다 통과 | 방법만 | 기준만 | McNemar p | max_cte 차 중앙 | 평균 | 방법이 작음 | 부호 p | Wilcoxon p | 최소 가능 p |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| xmobility_ft | parking_r3_curve_se_ccw | 1 | 1 | 0 | 0 | — | -0.36 | -0.36 | 1/1 | 1.000 | 1.000 | 1.000 |
| xmobility_ft | parking_r3_lap | 2 | 2 | 0 | 0 | — | -0.68 | -0.68 | 2/2 | 0.500 | 0.500 | 0.500 |
| xmobility_ft | parking_r3_obs_cones | 2 | 2 | 0 | 0 | — | -0.02 | -0.02 | 1/2 | 1.000 | 1.000 | 0.500 |
| xmobility_ft | parking_r3_obs_demo | 4 | 1 | 0 | 3 | 0.250 | 0.49 | 0.41 | 0/4 | 0.125 | 0.125 | 0.125 |
| xmobility_ft | parking_r3_obs_slalom | 2 | 0 | 0 | 2 | 0.500 | 0.68 | 0.68 | 0/2 | 0.500 | 0.500 | 0.500 |
| xmobility_ft | parking_r3_straight_south | 1 | 1 | 0 | 0 | — | -0.14 | -0.14 | 1/1 | 1.000 | 1.000 | 1.000 |
| xmobility_ft | straight | 1 | 1 | 0 | 0 | — | -0.14 | -0.14 | 1/1 | 1.000 | 1.000 | 1.000 |
| xmobility_ft | curve | 1 | 1 | 0 | 0 | — | -0.36 | -0.36 | 1/1 | 1.000 | 1.000 | 1.000 |
| xmobility_ft | obstacle | 8 | 3 | 0 | 5 | 0.062 | 0.49 | 0.37 | 1/8 | 0.070 | 0.023 | 0.008 |
| xmobility_ft | lap | 2 | 2 | 0 | 0 | — | -0.68 | -0.68 | 2/2 | 0.500 | 0.500 | 0.500 |
| xmobility_ft | 전체 | 12 | 7 | 0 | 5 | 0.062 | 0.06 | 0.09 | 5/12 | 0.774 | 0.470 | <0.001 |
| xmobility_zeroshot | parking_r3_curve_se_ccw | 1 | 1 | 0 | 0 | — | 0.69 | 0.69 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | parking_r3_lap | 2 | 1 | 0 | 1 | 1.000 | 0.66 | 0.66 | 0/2 | 0.500 | 0.500 | 0.500 |
| xmobility_zeroshot | parking_r3_obs_cones | 2 | 1 | 0 | 1 | 1.000 | 0.24 | 0.24 | 0/2 | 0.500 | 0.500 | 0.500 |
| xmobility_zeroshot | parking_r3_obs_demo | 4 | 0 | 0 | 4 | 0.125 | 0.35 | 0.27 | 1/4 | 0.625 | 0.375 | 0.125 |
| xmobility_zeroshot | parking_r3_obs_slalom | 2 | 0 | 0 | 2 | 0.500 | 0.53 | 0.53 | 0/2 | 0.500 | 0.500 | 0.500 |
| xmobility_zeroshot | parking_r3_straight_south | 1 | 1 | 0 | 0 | — | 0.02 | 0.02 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | straight | 1 | 1 | 0 | 0 | — | 0.02 | 0.02 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | curve | 1 | 1 | 0 | 0 | — | 0.69 | 0.69 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | obstacle | 8 | 1 | 0 | 7 | 0.016 | 0.41 | 0.33 | 1/8 | 0.070 | 0.023 | 0.008 |
| xmobility_zeroshot | lap | 2 | 1 | 0 | 1 | 1.000 | 0.66 | 0.66 | 0/2 | 0.500 | 0.500 | 0.500 |
| xmobility_zeroshot | 전체 | 12 | 4 | 0 | 8 | 0.008 | 0.53 | 0.39 | 1/12 | 0.006 | 0.002 | <0.001 |

| 방법 | 범위 | 둘 다 통과한 짝 | 랩 차 중앙 | 평균 | 방법이 빠름 | 부호 p | Wilcoxon p | 최소 가능 p |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| xmobility_ft | parking_r3_curve_se_ccw | 1 | 12.1 | 12.1 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_ft | parking_r3_lap | 2 | 32.8 | 32.8 | 0/2 | 0.500 | 0.500 | 0.500 |
| xmobility_ft | parking_r3_obs_cones | 2 | 29.9 | 29.9 | 0/2 | 0.500 | 0.500 | 0.500 |
| xmobility_ft | parking_r3_obs_demo | 1 | 27.3 | 27.3 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_ft | parking_r3_obs_slalom | 0 | — | — | 0/0 | — | — | — |
| xmobility_ft | parking_r3_straight_south | 1 | 13.5 | 13.5 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_ft | straight | 1 | 13.5 | 13.5 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_ft | curve | 1 | 12.1 | 12.1 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_ft | obstacle | 3 | 29.4 | 29.0 | 0/3 | 0.250 | 0.250 | 0.250 |
| xmobility_ft | lap | 2 | 32.8 | 32.8 | 0/2 | 0.500 | 0.500 | 0.500 |
| xmobility_ft | 전체 | 7 | 29.4 | 25.5 | 0/7 | 0.016 | 0.016 | 0.016 |
| xmobility_zeroshot | parking_r3_curve_se_ccw | 1 | 12.7 | 12.7 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | parking_r3_lap | 1 | 77.2 | 77.2 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | parking_r3_obs_cones | 1 | 78.4 | 78.4 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | parking_r3_obs_demo | 0 | — | — | 0/0 | — | — | — |
| xmobility_zeroshot | parking_r3_obs_slalom | 0 | — | — | 0/0 | — | — | — |
| xmobility_zeroshot | parking_r3_straight_south | 1 | 17.2 | 17.2 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | straight | 1 | 17.2 | 17.2 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | curve | 1 | 12.7 | 12.7 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | obstacle | 1 | 78.4 | 78.4 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | lap | 1 | 77.2 | 77.2 | 0/1 | 1.000 | 1.000 | 1.000 |
| xmobility_zeroshot | 전체 | 4 | 47.2 | 46.4 | 0/4 | 0.125 | 0.125 | 0.125 |

## 7. 실패한 회

| run_id | 방법 | 시나리오 | 방향 | seed | result | fail_reason | max_cte | 기준 실패 | log_path |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 20261206_004822_xmft_obs_demo_ccw_s1 | xmobility_ft | parking_r3_obs_demo | ccw | 1 | INTERVENED | max_dev:s 14.1 cte 2.02 m | 2.02 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_ft/runs/parking_r3_obs_demo_ccw_s1.json |
| 20261206_004330_xmft_obs_demo_cw_s1 | xmobility_ft | parking_r3_obs_demo | cw | 1 | INTERVENED | max_dev:s 22.4 cte 2.01 m | 2.01 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_ft/runs/parking_r3_obs_demo_cw_s1.json |
| 20261206_014126_xmft_obs_demo_cw_s2 | xmobility_ft | parking_r3_obs_demo | cw | 2 | INTERVENED | max_dev:s 22.1 cte 2.01 m | 2.01 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_ft/runs/parking_r3_obs_demo_cw_s2.json |
| 20261206_023301_xmft_obs_demo_cw_s3 | xmobility_ft | parking_r3_obs_demo | cw | 3 | INTERVENED | max_dev:s 21.5 cte 2.03 m | 2.03 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_ft/runs/parking_r3_obs_demo_cw_s3.json |
| 20261206_005045_xmft_obs_slalom_cw_s1 | xmobility_ft | parking_r3_obs_slalom | cw | 1 | INTERVENED | max_dev:s 22.0 cte 2.02 m | 2.02 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_ft/runs/parking_r3_obs_slalom_cw_s1.json |
| 20261206_015031_xmft_obs_slalom_cw_s2 | xmobility_ft | parking_r3_obs_slalom | cw | 2 | INTERVENED | max_dev:s 21.1 cte 2.00 m | 2.00 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_ft/runs/parking_r3_obs_slalom_cw_s2.json |
| 20261206_024613_xmft_obs_slalom_cw_s3 | xmobility_ft | parking_r3_obs_slalom | cw | 3 | INTERVENED | max_dev:s 21.5 cte 2.00 m | 2.00 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_ft/runs/parking_r3_obs_slalom_cw_s3.json |
| 20261206_022912_xmzs_lap_ccw_s3 | xmobility_zeroshot | parking_r3_lap | ccw | 3 | SUCCEEDED | long_stop:10.2 s | 1.51 | no_long_stop | data/eval/1206_cl60_zs/runs/parking_r3_lap_ccw_s3.json |
| 20261206_003317_xmzs_lap_cw_s1 | xmobility_zeroshot | parking_r3_lap | cw | 1 | SUCCEEDED | goal:goal_err 1.66 m | 1.99 | goal_reached | data/eval/1206_cl60_zs/runs/parking_r3_lap_cw_s1.json |
| 20261206_013316_xmzs_lap_cw_s2 | xmobility_zeroshot | parking_r3_lap | cw | 2 | INTERVENED | max_dev:s 11.4 cte 2.00 m | 2.00 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_zs/runs/parking_r3_lap_cw_s2.json |
| 20261206_022451_xmzs_lap_cw_s3 | xmobility_zeroshot | parking_r3_lap | cw | 3 | INTERVENED | max_dev:s 11.8 cte 2.01 m | 2.01 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_zs/runs/parking_r3_lap_cw_s3.json |
| 20261206_015823_xmzs_obs_cones_ccw_s2 | xmobility_zeroshot | parking_r3_obs_cones | ccw | 2 | SUCCEEDED | long_stop:17.7 s | 1.49 | no_long_stop | data/eval/1206_cl60_zs/runs/parking_r3_obs_cones_ccw_s2.json |
| 20261206_025158_xmzs_obs_cones_ccw_s3 | xmobility_zeroshot | parking_r3_obs_cones | ccw | 3 | SUCCEEDED | long_stop:14.5 s | 1.47 | no_long_stop | data/eval/1206_cl60_zs/runs/parking_r3_obs_cones_ccw_s3.json |
| 20261206_004943_xmzs_obs_demo_ccw_s1 | xmobility_zeroshot | parking_r3_obs_demo | ccw | 1 | INTERVENED | max_dev:s 87.5 cte 2.02 m | 2.02 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_zs/runs/parking_r3_obs_demo_ccw_s1.json |
| 20261206_014935_xmzs_obs_demo_ccw_s2 | xmobility_zeroshot | parking_r3_obs_demo | ccw | 2 | INTERVENED | max_dev:s 87.5 cte 2.02 m | 2.02 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_zs/runs/parking_r3_obs_demo_ccw_s2.json |
| 20261206_024104_xmzs_obs_demo_ccw_s3 | xmobility_zeroshot | parking_r3_obs_demo | ccw | 3 | CANCELED | long_stop:281.2 s | 1.49 | completed · no_long_stop · goal_reached · distance_ratio_ok | data/eval/1206_cl60_zs/runs/parking_r3_obs_demo_ccw_s3.json |
| 20261206_004504_xmzs_obs_demo_cw_s1 | xmobility_zeroshot | parking_r3_obs_demo | cw | 1 | SUCCEEDED | goal:goal_err 1.53 m | 1.70 | goal_reached | data/eval/1206_cl60_zs/runs/parking_r3_obs_demo_cw_s1.json |
| 20261206_014301_xmzs_obs_demo_cw_s2 | xmobility_zeroshot | parking_r3_obs_demo | cw | 2 | SUCCEEDED | goal:goal_err 1.47 m | 1.65 | goal_reached | data/eval/1206_cl60_zs/runs/parking_r3_obs_demo_cw_s2.json |
| 20261206_023433_xmzs_obs_demo_cw_s3 | xmobility_zeroshot | parking_r3_obs_demo | cw | 3 | SUCCEEDED | goal:goal_err 1.45 m | 1.67 | goal_reached | data/eval/1206_cl60_zs/runs/parking_r3_obs_demo_cw_s3.json |
| 20261206_005209_xmzs_obs_slalom_cw_s1 | xmobility_zeroshot | parking_r3_obs_slalom | cw | 1 | SUCCEEDED | goal:goal_err 1.54 m | 1.79 | goal_reached | data/eval/1206_cl60_zs/runs/parking_r3_obs_slalom_cw_s1.json |
| 20261206_015157_xmzs_obs_slalom_cw_s2 | xmobility_zeroshot | parking_r3_obs_slalom | cw | 2 | SUCCEEDED | goal:goal_err 1.59 m | 1.95 | goal_reached | data/eval/1206_cl60_zs/runs/parking_r3_obs_slalom_cw_s2.json |
| 20261206_024739_xmzs_obs_slalom_cw_s3 | xmobility_zeroshot | parking_r3_obs_slalom | cw | 3 | INTERVENED | max_dev:s 10.9 cte 2.00 m | 2.00 | completed · max_dev_ok · goal_reached · distance_ratio_ok | data/eval/1206_cl60_zs/runs/parking_r3_obs_slalom_cw_s3.json |

## 경고

없음
