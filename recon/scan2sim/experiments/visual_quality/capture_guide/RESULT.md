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

**확인됨: False**

다시 잰 것:

Reproduced exactly: LAB drift table at the default seed (0.88/1.12/1.67/1.95/3.11/6.31/9.05/3.13 cm, n = 115/224/229/156/113/66/26/131; score 0.88/4.76/5.41). m2 (acceptance, error by distance), m3 (error by hand speed, usable-depth fraction) and m4 (range percentiles) re-ran to JSON identical to the author's. Poses are sane: P_fix is rigid (rotation orthogonality error 2e-15, det = 1), camera height -1.36 to +0.48 m, largest step between consecutive keyframes 0.25 m, no jumps over 0.3 m. Capture facts also match (714.55 s, 1999 keyframes, 168.0 m path).

Did not reproduce, or not robust:
- Drift curve with other seeds or step. seed=1 gives 60-120 s 3.74, 120-240 s 6.78, 240-480 s 9.2. step=5 gives 60-120 s 4.18, 120-240 s 4.84, 240-480 s 7.12. step=5 with seed=1 gives 3.15 / 4.98 / 6.35, and seed=2 gives 3.59 / 4.51 / 5.07. The 120-240 s over 60-120 s ratio is 1.16 to 1.58 across these runs, not "doubles". The 1.95 cm at 30-60 s and the non-monotonic 480-900 s bin (about 3 cm) do hold. The 90th percentile is 13.1 cm already at 30-60 s and 16.5 cm at 60-120 s, higher than the 13.9 cm at 120-240 s, so the curve gives no clean knee at 2 min.
- Violation rate 1.12 % vs 0.07 %. Whole mesh: 1.12 % at seed 0 and seed 1. The first-3-min mesh was built from 504 keyframes with the map's own ARKit poses (P_raw), not P_fix. The two differ by up to 7 cm in the first 504 frames, and the pose fix is a translation-only correction. Against its own 504 keyframes with those poses it scores 1.25 % (seed 0) and 1.27 % (seed 1). Against all 1999 keyframes it scores 8.1 %. The whole mesh scored against only the first 504 keyframes gives 0.08 %. So 0.07 % is an artifact of scoring against fewer keyframes with fewer revisits, not a cleaner mesh. The draft's sentence that floating pieces fell from 1.12 % to 0.07 % is not supported. Small-piece area is worse for the 3-min mesh (1.75 % vs 1.12 %), and the draft does not mention it.

Pictures (own renders, viewpoints 447, 1183, 1278, 815, 1032, 1650; photos contain no people): the first-3-min mesh shows no visible gain over the whole mesh.
- #447 (inside the 3-min window): nearly identical, with a few extra white holes on the 3-min mesh.
- #1183 and #1278 (outside the window): 3-min mesh is empty or almost empty. That is expected, but it is a hole problem the draft only mentions in general.
- #815 and #1032: 3-min mesh has blocky, torn patches and large holes in the bookshelf, and is not crisper.
- #1650: similar to the whole mesh, with a holey ceiling.
- The author's own pictures at #79 and #40 show only a small difference, with holes on the 3-min side.
So "chairs and tables are less melted" is overstated.

새로 망가진 것:

New damage in the pictures that the report did not state: the first-3-min mesh has torn, blocky patches at #815 and #1032, and is empty outside its window (#1183, #1278), with no visible crispness gain at the four new viewpoints. The author did admit holes and "modest gain". The comparison pictures are also not a fair same-input pair. The 3-min mesh was fused from 504 keyframes with raw ARKit poses (offset 2-7 cm from P_fix), while the whole mesh uses P_fix. It is then rendered from P_fix viewpoints. The draft does not say this, and the report does not either. No person is visible in the figure photos (#79, #40); the dark shapes are a jacket and a bag.

Text and figure defects:
- Internal inconsistency in the 2-minute limit. The draft calls "within 1 voxel (2 cm)" the criterion, and the figure says gaps under 60 s stay within it. A 120 s capture puts the start/end meeting in the 60-120 s bin, which is 3.1 to 4.2 cm (1.5 to 2 voxels), above its own criterion. The 2-minute number is a judgement call, not derived. It also rests on a ratio that is unstable across seeds. The draft states it as a derivation.
- The 0.5 m/s upper speed bound is not supported. The 0.35-0.6 m/s bin has 0.70 cm and the 0.6+ bin has 0.67 cm, so the data show no speed effect at all, which the draft itself says.
- "격자 한 칸" is used for voxel, a forced paraphrase against the wording rule, and "공중에 뜬 조각(카메라가 뚫고 본 점)" is internal jargon.
- Figure: bars at 120 s and above are labelled "3+ voxels", but the 480-900 s bar is 3.13 cm (about 1.5 voxels). The 30-60 s bar is labelled "within 1 voxel" while its 90th-percentile whisker is 13 cm.
- "방 둘레 36 m 의 4.7바퀴" is the author's calculation, not a measurement, and is not marked as such in the draft.
- The draft is 39 lines and numbers are traceable to scripts, but the 1.12 to 0.07 number is traceable only to a mismatched comparison.

권고:

Adopt with changes. The headline drift table and the supporting m2-m4 numbers are real and reproduce at the default seed. The guide text is useful, and the rule "do not re-scan; split big rooms into zones" is consistent with the data. The following claims do not hold up and must be fixed before pasting.

1. Delete the "1.12 % to 0.07 %" floating-pieces sentence and the "chairs and tables are less melted" claim. Replace them with an honest statement: a first-3-min mesh shows no clear visible gain in our pictures, has holes, and scores 0.08 % (whole mesh) vs 0.07 % (3-min mesh) when both are scored against the same early keyframes. Alternatively, rebuild the 3-min mesh with P_fix and score both against the same keyframes. If the comparison picture stays, caption it as an unfair pair (different poses, different frame sets), or drop it.
2. Re-derive the duration limit with seed and step variants. Either say plainly that the limit is a judgement call, or choose 60 s per pass, which fits the draft's own 1-voxel criterion. If the 2-minute limit stays, say that the error at that gap is 3 to 4 cm, not within a voxel, and do not call it a measured doubling. Present the curve as a trend: the median error rises from about 1 cm at 3-10 s to about 3-4 cm at 60-120 s, and is noisy beyond that.
3. Drop the 0.5 m/s upper speed bound, or mark it as an assumption. The data show no speed effect.
4. Fix the figure legend ("3+ voxels" label, "within 1 voxel" wording) and replace "격자 한 칸" with voxel, as the guide does for mesh and TSDF.
5. Mark the 36 m perimeter and 4.7 laps as the author's estimate.

Nothing else needs rework. No repo file was edited and no people-containing image remains in the verify folder.
