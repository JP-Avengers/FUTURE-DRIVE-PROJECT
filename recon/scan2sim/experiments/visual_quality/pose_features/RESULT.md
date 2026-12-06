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

**확인됨: True**

다시 잰 것:

Every headline number reproduces, and a cold re-run of run.py gives bit-identical poses (0.000 cm difference) for both the full and the dense-only variant.

**LAB, shared metrics (my runs, from the saved poses.npy)**

| | baseline (P_fix) | pose_features | dense only | features only |
|---|---|---|---|---|
| long_cm, default seed | 4.76 | 3.28 | 3.33 | 4.28 |
| short_cm, default seed | 0.88 | 0.86 | 0.89 | 0.95 |
| long_cm, seed=1 step=5 | 3.96 | 2.91 | 3.03 | not run |
| short_cm, seed=1 step=5 | 0.84 | 0.77 | 0.77 | not run |
| violation_rate | 1.12 % | 0.65 % | 0.69 % | not run |
| pieces | 3165 | 2165 | 2553 | not run |

- Per-bin medians and p90 match the report exactly, including the worse p90 at 10-30 s (8.36 to 11.65) and 30-60 s (13.07 to 15.47).
- With seed=1 step=5 the 240-480 s bin does not improve (6.35 to 6.42).
- Still "partial": long_cm is under 3.5 on both samples and above the 2.5 pass line on both.
- Runtime: 215.8 s full (reported 223.8), 33.0 s dense-only (reported 31.4).

**Fairness**
- s2c.build_mesh with P_fix reproduces the engine's stock mesh exactly (1,887,389 triangles, 3165 pieces, 1.12 %), so the baseline in the pictures is the right one.
- My rebuild with the new poses matches the builder's mesh exactly (1,651,749 triangles).
- Both sides use the same depth, poses and fusion. Parameters were tuned on LAB with the shared metric, which the report admits.
- The dense term minimises nearly the same quantity the drift metric measures, so I added two checks that do not depend on it (below).

**Pose sanity (LAB)**
- All 1999 poses are finite and rigid (orthogonality error 3e-15, determinant 1).
- Camera height range is unchanged (-1.36 to 0.48 m in the map frame; per-keyframe change -3.5 to +4.1 cm).
- Consecutive-keyframe motion is smoother than the baseline: largest step 19.7 cm versus 25.4 cm, and largest departure from ARKit relative motion 5.1 cm versus 24.8 cm.
- Moves versus P_fix: median 4.1 cm, p90 13.0, max 32.0, as reported.

**Independent check 1: mesh rendered from 100 keyframes against the sensor depth and the photo (LAB)**

| | baseline | pose_features | dense only |
|---|---|---|---|
| median depth error | 1.21 cm | 0.72 cm | 0.76 cm |
| pixels more than 10 cm off | 8.68 % | 5.89 % | 7.26 % |
| holes where the sensor has depth | 0.10 % | 0.04 % | 0.05 % |
| colour difference to the photo (L1, 0-255) | 27.12 | 25.41 | 26.16 |

- Colour is better in 75 views and worse in 16 versus the baseline.
- Mesh area fell from 294 to 263 m2 while holes also fell, so the lost area is doubled layers, not real surfaces.

**Independent check 2: SIFT matches across passes, no pose gate (217 RANSAC-verified pairs of 2500 tried)**
- Median 3D gap: baseline 3.11 cm, pose_features 2.19, dense-only 2.91, features-only 1.97.
- Only dense-only is truly held out here: it is better than baseline in 46.5 % of pairs and worse in 26.7 %.

**CORRIDOR**
- 0-3 s: 1.80 to 1.71 (seed=1 step=5: 1.73 to 1.73). 3-10 s: 1.79 to 1.34 (1.64 to 1.19).
- violation_rate 0.02 % both; pieces 12476 to 11958; poses moved median 1.5 cm, max 8.2.
- Render check is neutral (depth 1.69 to 1.66 cm, colour 18.49 to 18.44). Pictures at keyframes 60, 400 and 1100 look the same.

**Other report numbers checked against result.json, metrics.json and the logs**
- Match: 886 anchors, 6415 candidates, 615 accepted, 8 pruned, the rejection counts, 4 jumps, dense pairs 6400 / 4113 used, residuals 0.96 / 0.52 / 0.48, the 83 % edge agreement, the strict-10 cm numbers, the 3.19-3.37 tuning range, the focal range 1325-1412 versus 1349, and the folder size.
- Not re-run: the viewpoint-79 region figure (3.09 to 1.66 cm), the range-bias figures, and the "about 5 %" acceptance rate at 60-480 s.
- Loop-edge precision: the 6 pairs in loop_pairs_1.jpg all show the same place with coherent matches.

새로 망가진 것:

No new damage to real objects in any view I rendered: nothing missing, no new doubled surfaces, no torn textures. I looked at 447, 815, 1183, 1278, 1650, 1919, then the four views where the new mesh scored worst (623, 1643, 23, 1143), the keyframes that moved most (506, 760, 910, 1529, 1624), and corridor 60, 400, 1100.

**Small local artefacts the report does not list**
- **79:** a floating bluish fragment above the table is larger than in the baseline (dense-only does not have it).
- **23:** the table leg is thinner, with small holes.
- **1278:** grey smudges on the white desk top.
- **1643:** a darker smear along the ceiling lamp rail.
- **1183:** a slightly larger hole at the right edge, although the tear across the cable tray closes.

**Where it is better**
- 815: the shelf is single and has fewer holes.
- 1278 and 1624: the whiteboard is no longer torn and its stand legs appear.
- 1650: blinds and window frame are sharper.
- 1446: confirmed as reported (one chair instead of two, PC case recognisable).

**Unchanged, as the report says**
- 79 and 0: chairs at the table are still melted blobs. The "crisper furniture at 79, 1446, 0" criterion is met only at 1446.

**Pairs that got worse on the drift metric**
- About 3 % of pairs in the 10-60 s bins are more than 2 cm worse, and 11 % in the 120-240 s bin.
- The worst ones (1528-1624: 2.8 to 32.7 cm; 760-856: 1.3 to 18.6 cm) involve keyframes 503-510, 757-767, 908-915 and 1527-1532.
- These are keyframes where the engine poses, not ARKit, step 20-25 cm away from their neighbours. The new poses undo that step, and the pictures show the new poses are the correct ones: at 760, 910 and 1529 the new render matches the photo and the baseline render does not.
- At 15 such keyframes the rendered-versus-sensor depth error falls from a median 3.4 cm to 1.4 cm (keyframe 910: 33.8 to 1.4 cm).
- So the worse p90 is the metric counting occlusion pairs (a free-standing whiteboard 30 cm in front of the wall), not pose damage. The report gives the occlusion reading but does not mention that it repairs these engine-pose errors.

**One conclusion I do not agree with**
- The report says the features give "no measurable gain" over the dense term. That holds only on the default-seed drift metric (3.28 versus 3.33).
- On the mesh, the full version beats dense-only: colour is better in 60 of 100 views and worse in 8, pixels more than 10 cm off are 5.89 % versus 7.26 %, and pieces are 2165 versus 2553.
- The builder's own larger sample in tune1.log shows the same direction (2.92 versus 3.29).

권고:

Adopt with changes, as a partial improvement. It does not meet the pass line (long_cm 3.28 against 2.5) and it does not fix the melted chairs at viewpoints 79 and 0.

**Why adopt**
- The numbers are real and reproducible, and the comparison is fair.
- Violation rate, debris count, rendered depth error and colour agreement all improve on LAB, and CORRIDOR is not harmed.
- It also repairs about 25 keyframes that the engine's pose fix had misplaced by 20-30 cm.

**Changes**
1. **Keep the feature stage on by default.** Do not drop it on the strength of the drift metric alone: the mesh-level measures show it adds to the dense term. Offer dense-only (33 s instead of 216 s) as a fast mode with slightly lower quality.
2. **Do not judge the 2.5 cm line with the current drift metric.** It counts occlusion pairs and rewards the engine's wall-snapped poses. The strict 10 cm variant, or the render-versus-sensor check in v3_render.py, is a fairer measure.
3. **Test on a second multi-pass capture before it goes near the engine.** All weights were tuned on this one LAB capture, and the dense term only works when the starting poses are within about 8 cm.
4. **Tell the engine owners about the pose-fix steps** at keyframes 503-510, 757-767, 908-915 and 1527-1532. This is separate from this task.

The remaining furniture melt at 79 and 0 is probably not pose drift, so it needs a different stage (fusion or texturing), not more pose work.

Everything I produced is in <SCRATCH>/vt2/pose_features/verify (scripts v1 to v10, their JSON results, and the pics_*.jpg and crop_*.jpg pictures).
