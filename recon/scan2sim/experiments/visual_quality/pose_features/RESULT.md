# 자세 바로잡기 (특징점) — 결과

엔진에 연결 안 됨. 시험 자료(촬영본 · 그림 · 메쉬)는 저장소에 없음. 아래 `<SCRATCH>` `<REPO>` `<PYTHON>` 은 작업한 PC 의 경로를 지운 자리표.

**상태(만든 쪽 보고): partial**

아래는 에이전트 보고 원문(영어)이다.

## 무엇을 만들었나

Built run.py: SIFT loop constraints + robust pose graph + a joint dense term, giving corrected poses for every keyframe. On LAB it reaches long_cm 3.28 (baseline 4.76): inside the "partial" band (<= 3.5), not the pass line (<= 2.5). short_cm is 0.86, violation rate falls from 1.12 % to 0.65 %, and CORRIDOR does not get worse. Furniture is only slightly crisper, and not at all three required viewpoints.

**The main finding is negative for the assigned approach.** The feature loop edges alone barely help; almost all of the gain comes from the dense term, which works without them:

| LAB variant | long_cm | short_cm | runtime |
|---|---|---|---|
| baseline (P_fix) | 4.76 | 0.88 | - |
| feature edges + pose graph only | 4.28 | 0.95 | 79 s with cached features |
| dense term only (no SIFT, no video decode) | 3.33 | 0.89 | 31 s |
| both (default) | 3.28 | 0.86 | 224 s |

The 3.33 vs 3.28 difference is within the metric's noise (tuning variants ranged 3.19-3.37), so the features cost about 190 s for no measurable gain on this capture.

**What the pipeline does**
1. Picks 886 anchor keyframes (of 1999) by motion.
2. Runs SIFT on the video frame at 960x720 and lifts keypoints to 3D with the 256x192 depth, rejecting invalid and edge depths.
3. Takes anchor pairs more than 20 s apart whose poses say the views overlap (6415 pairs).
4. Matches with a ratio test plus mutual nearest neighbour, gated to 0.75 m by the pose prior, then 3D-3D RANSAC + Kabsch.
5. Filters by inlier count (>= 12), 3D spread, image coverage, pose-prior sanity, and dense verification after a joint point-to-point + point-to-plane refinement.
6. Solves a pose graph over all keyframes: ARKit relative-motion edges (weakened at 4 detected jumps), loop edges with a line-process weight and pruning, a gravity prior to ARKit, and a robust position prior to the engine poses.
7. Adds the dense term: point-to-plane agreement between about 4100 overlapping anchor pairs, re-linearised 3 times and solved jointly with the above. Each pair enters with its full 6x6 information, so planes do not cause sliding.

**Why features gave little here**
- Only 615 of 6415 candidates pass. The room is white desks, tiles and walls; many passes are close-ups from very different angles; the filtered depth covers only about 3 m, so far keypoints have no 3D.
- Accepted edges cluster at 20-60 s gaps and start-versus-end of the capture; only about 5 % of candidates in the 60-480 s gaps were accepted in the development run.
- Where features did match, the engine poses were already close (median 2.6 cm apart), so there was little for them to fix.

**Loop-edge precision:** 12 of 12 randomly drawn accepted pairs show the same place with coherent matches. 8 of 615 edges were pruned, and 83 % agree with the final poses within 5 cm and 2 degrees.

**Why long_cm stalls around 3.3:** the worst remaining pairs I looked at are occlusion cases, not pose errors. One frame looks under a desk or inside a shelf; the other sees the desk top or the boxes in front. The metric's "same surface" test (50 % of points within 40 cm) lets these through. The 480-900 s bin, which is mostly genuine revisits, improved from 3.13 to 2.07 cm. This reading rests on about ten pairs I inspected, not a proof.

**Pictures (LAB)**
- 1446: the doubled chair in front of the desk becomes one chair, the PC case under the desk is recognisable, and the shelf's right end is cleaner.
- 1032: the bookshelf's doubled left edge becomes a single edge.
- 1776: dark floating debris in front of the shelf is gone.
- 79 and 0: essentially unchanged; chairs at the table are still melted blobs. Cross-pass depth disagreement around viewpoint 79 did halve (3.09 to 1.66 cm), so what remains there is probably not pose drift.

## 잰 숫자

**LAB, s2c.driftcurve median cm per gap bin (pairs in brackets)**

| gap (s) | before (P_fix) | after |
|---|---|---|
| 0-3 | 0.88 (115) | 0.86 (115) |
| 3-10 | 1.12 (224) | 0.98 (219) |
| 10-30 | 1.67 (229) | 1.36 (235) |
| 30-60 | 1.95 (156) | 1.32 (153) |
| 60-120 | 3.11 (113) | 2.82 (112) |
| 120-240 | 6.31 (66) | 3.83 (69) |
| 240-480 | 9.05 (26) | 8.03 (26) |
| 480-900 | 3.13 (131) | 2.07 (134) |

| LAB | before | after |
|---|---|---|
| drift_score short_cm | 0.88 | 0.86 |
| drift_score long_cm | 4.76 | 3.28 |
| drift_score ratio | 5.41 | 3.81 |
| violation_rate | 1.12 % | 0.65 % |
| pieces | 3165 | 2165 |
| small pieces | 3075 | 2081 |
| small area | 1.12 % | 1.06 % |
| triangles | 1,887,389 | 1,651,749 |

- p90 got worse in two bins: 10-30 s 8.36 to 11.65 cm, 30-60 s 13.07 to 15.47 cm. It improved at 480-900 s (8.31 to 5.18).
- Supplementary, not the shared metric: same pairs, per-pair median over points within 10 cm only (leaves out occluded points). long 3.13 to 2.12, short 0.82 to 0.75.
- Cross-pass disagreement around viewpoint 79 (48 keyframes, 4 passes, gap > 20 s): median 3.09 to 1.66 cm, p90 5.80 to 2.67. Measured on a development run with the same parameters (t_region.py).

**LAB run details (out_lab/result.json)**
- 886 anchors, 6415 candidate pairs, 615 accepted edges, 8 pruned.
- Rejections: few_matches 3498, ransac 1891, spread 203, prior 4, dense 26, feat_rms 178.
- 4 ARKit jump steps weakened (keyframes 1779, 1780, 1813, 1877; 0.8-3.2 cm).
- Dense pairs 6400, 4113 used; median residual 0.96, 0.52, 0.48 cm over the 3 iterations.
- Poses moved versus engine poses: median 4.1 cm, p90 13.0, max 32.0; rotation median 0.30 deg, max 1.42.
- Runtime 223.8 s: features 118.6 (video decode + SIFT), loop edges 68.0, dense 32.2, pose graph 0.8. Engine mesh build with the new poses took about 10 s.

**CORRIDOR (single pass, no long-gap pairs exist)**

| | before | after |
|---|---|---|
| 0-3 s | 1.80 | 1.71 |
| 3-10 s | 1.79 | 1.34 |
| violation_rate | 0.02 % | 0.02 % |
| pieces | 12476 | 11958 |

- 0 loop candidates, so only the dense term acted (330 of 347 pairs used).
- Poses moved median 1.5 cm, max 8.2 cm. Runtime 37.1 s.

**Commands that produce these**
- `run.py <job> <out_dir> --eval` writes result.json with the drift curves.
- `evaluate.py <job> <out_dir> [viewpoints]` writes metrics.json (drift, violation, components, strict variant) and the pictures.
- Ablations: `run.py <LAB> abl_features_only --reuse --no-dense --eval` and `run.py <LAB> abl_dense_only --no-features --eval`.

## 돌리는 법

```
cd <SCRATCH>/vt2/pose_features
PY="<PYTHON>"

# poses + JSON: writes <out_dir>/poses.npy, result.json, features.npz
PYTHONUTF8=1 "$PY" run.py <job> <out_dir> [--eval] [--reuse] [--no-features] [--no-dense]

# shared metrics, mesh via s2c.build_mesh, pictures: writes metrics.json, build/mesh_raw.ply, compare.png, compare_zoom.png
PYTHONUTF8=1 "$PY" evaluate.py <job> <out_dir> 79,1446,0,1032,1776
```

- `--eval` adds the before/after drift curves to result.json.
- `--reuse` takes `<out_dir>/features.npz` and skips the video decode and SIFT.
- `--no-features` is the dense-only variant; `--no-dense` is the features-only variant.

Runtime on the shared laptop, 3 worker threads:
- LAB full run: 224 s (features 119 s, loop edges 68 s, dense 32 s).
- LAB dense-only: 31 s.
- CORRIDOR: 37 s.
- evaluate.py: about 1-2 min (mesh build about 10 s).

Run from the pose_features folder; run.py imports pfeat.py from there, and pfeat.py adds the common folder for s2c.

## 알려진 문제

**Against the pass criterion**
- long_cm is 3.28, not <= 2.5: partial only.
- The 240-480 s bin barely moved (9.05 to 8.03, 26 pairs) and 120-240 s is still 3.83.
- p90 got worse at 10-30 s (8.36 to 11.65) and 30-60 s (13.07 to 15.47): some individual pairs are now worse even though the medians improved.
- "Crisper furniture at 79, 1446, 0" is not met as written: visible but modest at 1446, essentially none at 79 and 0. Chairs at the table are still melted.

**Limits of the feature stage**
- It contributes almost nothing measurable beyond the dense term on this capture, and costs about 190 of the 224 s.
- Features alone make two mid-range bins worse: 10-30 s 1.67 to 2.14, 60-120 s 3.11 to 4.27.
- Edge rotations look noisy: 1.5 deg median difference from the ARKit prior, and still 1.0 deg median against the final poses.
- I did not try 2D-3D (PnP) matching for keypoints without depth, which is the obvious way to get more edges on whole-room views.

**Not validated**
- The dense term only associates surfaces within 8 cm, so it relies on the engine poses already being that close. Feature edges should matter when drift is larger, but no such capture was tested.
- The occlusion explanation for the remaining long-gap error comes from about ten inspected pairs; the 10 cm variant is my own supplementary number, not a shared metric.
- Loop-edge precision was checked by eye on 12 pairs only. Two of them include the mirror above the sink; no mirror or blank-wall masking was implemented, only RANSAC, dense verification and the robust optimiser.
- The pose graph keeps a robust position prior to the engine poses (sigma 10 cm) and a gravity prior to ARKit (0.3 deg), so it would not fully correct a capture where the engine poses are badly wrong.
- Information weights and odometry sigmas were set by hand and tuned on this one LAB capture; variants all landed at 3.19-3.37, so the result is not sensitive, but there is no second multi-pass capture to confirm.
- A signed range bias under the engine poses (other frame reads about 3.6 cm farther at 3-4 m, 6.8 cm at 4-5 m) disappears after optimisation. I cannot tell whether that was real pose error or the optimiser absorbing a LiDAR range bias; samples were 22-42 pairs.

**Observations outside this task**
- The engine uses one focal length for all keyframes (1349 px at full resolution), while per-frame ARKit values on LAB range 1325-1412 (most within about ±1.3 %). I followed the engine's constant so poses stay consistent with its fusion and the metric; the effect on the mesh was not measured.
- ARKit jump detection (60 Hz second-difference) found only 4 small steps on LAB (0.8-3.2 cm), far fewer than the "dozens" the engine flagged; slow relocalisations are not detectable this way.

**Housekeeping**
- The folder is about 950 MB including development caches (cache/, dev_mesh1/) and scratch scripts (t_*.py, patch*.py, explore*.py); these are not needed to run the deliverable.
- Development logs (tune1.log, exp1.log) used 498 feature edges because cached descriptors were floor-quantised to 8 bits; this is fixed (round + renormalise on load), and the final runs use 615 (cold) or 611 (--reuse).

## 따로 검증한 결과

아직 검증 전.
