# 촬영 안내 초안 — 결과

엔진에 연결 안 됨. 시험 자료(촬영본 · 그림 · 메쉬)는 저장소에 없음. 아래 `<SCRATCH>` `<REPO>` `<PYTHON>` 은 작업한 PC 의 경로를 지운 자리표.

**상태(만든 쪽 보고): pass**

아래는 에이전트 보고 원문(영어)이다.

## 무엇을 만들었나

I wrote a 39-line Korean draft addition to the capture guide (not pasted into the repo) and two figures. The draft matches the guide's headings, tables and tone. It covers why long captures with repeated passes blur furniture, the measured gap-versus-disagreement table, a 2-minute capture limit with the derivation, one loop with no re-scanning, splitting big rooms into zones, speed and distance, mirrors/glass/black/blank walls, and a checklist. Two statements are marked as outside information, not our measurement: the mirror/glass LiDAR behaviour and the blank-wall ARKit tracking problem.

The duration limit comes from the curve. The mesh voxel is 2 cm. Views of the same surface within 60 s differ by 1.95 cm (one voxel), 60-120 s by 3.11 cm, and the disagreement doubles to 6.31 cm at 120-240 s. In a single loop the start/end meeting point is the largest time gap, so the limit is 2 minutes. This contradicts the existing guide's "5분 안쪽", and the draft suggests tightening it to 2 minutes. The 0.3 m/s lower speed bound is 36 m perimeter / 120 s.

The measurements also show:
- Walking speed barely matters for depth consistency (0.5 cm at under 0.1 m/s, 0.67 cm at 0.6 m/s or more). Capture length matters more.
- Usable depth ends at about 4.3 m (99th percentile), maximum 5.0 m.
- Whole-room far views have only 43-48 % of pixels with depth, against 78-95 % for close views.
- The first-3-minute mesh is less melted at tables and chairs but has holes, and it is not clean.

Figures:
- fig_drift_curve.png: the drift curve, with the 2 cm voxel line and the 0.88 cm noise line.
- fig_compare_12min_vs_3min.png: photo / whole 12 min mesh / first 3 min mesh at viewpoints 79 and 40.

## 잰 숫자

LAB drift curve (python m1_drift.py, s2c.driftcurve with P_fix; matches the baseline exactly), median cm by gap: 0-3 s 0.88 (n=115), 3-10 s 1.12 (224), 10-30 s 1.67 (229), 30-60 s 1.95 (156), 60-120 s 3.11 (113), 120-240 s 6.31 (66), 240-480 s 9.05 (26), 480-900 s 3.13 (131). drift_score: short 0.88, long 4.76, ratio 5.41.
Capture facts (m1_drift.py): 714.6 s, 1999 keyframes, path length 168.0 m (about 0.235 m/s average, 4.7 laps of a 36 m perimeter; the 36 m perimeter is my calculation from 10x8 m). Time above 0.8 m/s is 0.56 %.
Sub-window curves (m2_windows.py): the 60-120 s bin is 1.92 cm (n=39) inside the first 180 s and 3.06 cm (n=54) inside the first 300 s. It is noisy: the 180-360 s window gives 13.18 cm (n=26).
Same-surface pair acceptance falls from 62.8 % at 0-3 s to 0.9 % at 240-480 s (m2_windows.py).
Short-gap error by distance (m2_windows.py): median 0.94-1.35 cm from 0.3 to 3.5 m, no clear trend. The 90th percentile is 15.4 cm under 1 m and about 5.5-6.3 cm from 1 to 3.5 m.
Error by hand speed, gap up to 3 s (m3_speed_depth.py): 0-0.1 m/s 0.50 cm (22 pairs), 0.1-0.2 0.55 (196), 0.2-0.35 0.62 (523), 0.35-0.6 0.70 (750), 0.6 or more 0.67 (348).
Usable-depth fraction per keyframe (m3_speed_depth.py): median 0.867, p10 0.651. By viewpoint: #0 0.475, #1446 0.431, #79 0.783, #1032 0.95, #1650 0.90, #1776 0.659.
Depth range, 2.98 M valid points (m4_range.py): median 1.03 m, p99 4.26 m, p99.9 4.92 m, max 5.0 m, under 0.5 m 10.1 %, over 3.5 m 2.5 %.
Whole 12 min mesh vs first 3 min mesh (m5_compare.py), 488 keyframes in the first 180 s: violation rate 1.12 % vs 0.07 %; triangles 1,887,389 vs 959,016; small-piece area 1.12 % vs 1.75 %. The first-3-min violation rate is measured only against its own 488 keyframes (it sees 75.5 % of vertices, the whole mesh 97.8 %), so it is not a like-for-like pair.
Corridor (m5_compare.py): 142.7 s single pass, 0-3 s 1.80 cm, 3-10 s 1.79 cm, no usable pairs beyond 10 s. It cannot test the revisit effect.

## 돌리는 법

bash <SCRATCH>/vt2/capture_guide/run_all.sh
This runs, with PYTHONUTF8=1 and <PYTHON>, in this order: m1_drift.py, m2_windows.py, m3_speed_depth.py, m4_range.py, m5_compare.py, fig_drift.py. Python 3.11, no new packages, about 5 minutes. Individual scripts run on their own. m1 takes 3 s.
Warning: m3_speed_depth.py and m4_range.py also write contact-sheet PNGs that contain people. I deleted those files and the run_all.sh comments say to delete them again.

## 알려진 문제

- Viewpoint 0 was replaced by 40 in the comparison picture. The photo at #0 has a faint reflection of a person in the window. Photos #1450, #1776 and #1920 also show people, so I did not use them.
- The comparison picture shows only a modest gain from the first 3 minutes: chairs are still soft and melted, and it has white holes where the first 3 minutes did not scan. At viewpoints 150, 250 and 350 the two meshes looked almost the same, so the gain is local to areas passed several times.
- The 2-minute limit is one reading of one curve from one room. Bins above 120 s have few pairs (26 to 131). Per-window medians are noisy (13 cm at 60-120 s in one window).
- The 480-900 s bin is lower (3.13 cm) and non-monotonic. I could not explain it. The draft says so.
- Corridor and single-pass drift without revisits is not measured. The corridor has no same-surface pairs beyond 10 s, so the draft says the corridor advice is unverified.
- Distance: the median error does not grow with distance from 0.3 to 3.5 m. The draft keeps the existing 0.5-3 m rule on the usable-depth evidence, not on an error-versus-distance trend. The p90 error is large under 1 m (15 cm), cause not investigated.
- Mirror and glass: no measurement. I did not render the mirror viewpoint 1776 because a person is in its photo. The mirror/glass and blank-wall statements are outside information with nothing measured here.
- Black/glossy and blank-wall depth: only checked by eye from depth images. I did not measure it and the draft says so.
- Mesh comparison metrics are not like-for-like. The first-3-min violation rate is measured against 488 keyframes, the whole mesh against all 1999.
- The figure labels are English ASCII, as required. The drift figure's colour lines are BGR-coded and render blue, which is fine. The 480-900 bar is red like the other long gaps.
- The draft references `fig_drift_curve.png` and `fig_compare_12min_vs_3min.png` by bare name. A teammate must put them in docs and fix the path. It also proposes changing the existing guide's "5분 안쪽" row, and I did not edit that file.
- The draft has no instruction for merging zone captures, because the existing guide takes one capture per upload and I did not check whether zones can be combined.

## 따로 검증한 결과

아직 검증 전.
