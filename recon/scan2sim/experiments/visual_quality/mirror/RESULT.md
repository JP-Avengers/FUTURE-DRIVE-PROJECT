# 거울 · 구멍 — 결과

엔진에 연결 안 됨. 시험 자료(촬영본 · 그림 · 메쉬)는 저장소에 없음. 아래 `<SCRATCH>` `<REPO>` `<PYTHON>` 은 작업한 PC 의 경로를 지운 자리표.

**상태(만든 쪽 보고): pass**

아래는 에이전트 보고 원문(영어)이다.

## 무엇을 만들었나

Built a mirror detector and repair outside the repository; it finds the LAB mirror and nothing else, and reports zero mirrors on CORRIDOR. The detection rule is our own adaptation, not a published method.

How it works (per wall plane from vt.find_planes, 4 cm grid, scene coordinates):
- (a) Proposal: cells that at least 6 keyframes looked at, where under 40 % measured the wall, nothing stood in front, and at least 40 % had no depth or depth behind the wall.
- (b) Enclosure: wall on left, right and top; wall or furniture below; region does not reach the floor.
- (c) Depth test: bounce each camera ray off the plane into the scan and compare the predicted range with the measured one (tolerance 10 cm + 3 %). Needs at least 200 points from 5 keyframes and 60 % agreement.
- (d) Photo test, which I added and which needs no depth: colours seen inside the region must correlate with the scan colours where the bounced rays land (median correlation at least 0.45 over 5 or more keyframes).
- A region is a mirror only if all of these pass.

Why (d) was needed: test (c) as proposed cannot separate a mirror from an opening when the reflected surface is perpendicular to the mirror (side wall, floor, ceiling), because such a surface looks the same mirrored or continued. On the LAB mirror 99 % of the depth evidence is exactly that case (the side wall with the blinds).

Repair of a detected mirror:
- Pick one photo: whole mirror in view, unoccluded, sharp, and not so frontal that the person holding the phone is in it (keyframe 279 was chosen).
- Refine the outline on that photo, because the grid outline was about 8 cm short at the top and right. Refined mirror size 0.634 x 0.938 m.
- Remove scan faces on the wall inside the patch, and faces behind the wall that could only have been measured through the mirror. Faces confirmed by 2 or more keyframes from elsewhere are kept.
- Place a flat patch 1 cm in front of the wall, textured from the photo and colour-matched to the surrounding wall. If no photo qualifies it falls back to the neutral wall colour.

Windows and glass: a region that is enclosed and seen through but fails (c) is labelled "glass" and left untouched, with the backdrop behind it. Neither capture produced such a label; the two LAB window regions fail enclosure because of the blinds, and also fail (c) and (d).

All other holes use vt.backdrop unchanged (boundary walls plus ceiling cap).

An earlier attempt at this same step had left its own outputs in this folder (<SCRATCH>/vt2/mirror/lab_out and cor_out). Its independent implementation reached the same result: one LAB mirror on the same wall at nearly the same place, zero on CORRIDOR, identical white-pixel numbers.

## 잰 숫자

DETECTION, LAB (python fix.py <LAB> out_lab, all 1999 keyframes): 18 proposals, 1 mirror, 0 glass.

The mirror (wall with normal [0.99, -0.14, 0], d = -3.18):
- Grid outline x 2.70-3.26 m, z 0.92-1.80 m, area 0.47 m2, box fill 0.96.
- Enclosure 0.93 (left 1.0, right 0.91, top 0.83, bottom 0.95).
- Keyframe observations inside: 20.1 % on the wall, 14.7 % behind, 59.4 % no depth.
- Depth test: 1190 points from 18 keyframes, median 0.76 m behind the wall, ray agreement 0.845, residual median -2.3 cm (MAD 2.2 cm). Reflected points within 6 cm of the scan: 82.7 %; within 10 cm: 94.8 %.
- 99 % of that depth evidence lands on a surface perpendicular to the mirror; only 16 informative points.
- Photo test: correlation median 0.70 over 23 keyframes (0.81 on the 19 most frontal), left-right-flipped control 0.36.

The other 17 LAB proposals are not mirrors. Only 2 of 18 pass size + enclosure + off-floor: the mirror, and a 0.11 m2 spot in the bookshelf with no depth behind it.
- Two window regions (4.17 and 2.16 m2): ray agreement 0.057 and 0.046, photo correlation 0.23 and 0.07.
- Regions on furniture planes inside the room reach ray agreement 0.70-0.90 but fail enclosure and the photo test.
- Full list with every score: out_lab/result.json and props_lab.json.

Sensitivity on LAB (python detect.py <LAB> tag N):
| Keyframes used | Mirror found | Points / keyframes | Ray agreement | Photo correlation |
| every 2nd | yes | 698 / 11 | 0.82 | 0.71 |
| every 4th | yes | 447 / 5 (at the 5-keyframe minimum) | 0.83 | 0.60 |
| every 8th | no (no proposal at all) | - | - | - |

DETECTION, CORRIDOR (python fix.py <CORRIDOR> out_cor, all 1524 keyframes): 178 proposals, 0 mirrors, 0 glass, 0 faces removed.
- 0 of 178 pass size + enclosure + off-floor.
- 9 pass the depth test, 4 pass the photo test, 1 passes both: an open restroom alcove beside a pillar (ray agreement 0.998, correlation 0.52). It is rejected only because it is not enclosed and reaches the floor.

REPAIR, LAB:
- Patch x 2.655-3.349 m, z 0.912-1.910 m.
- Removed 23,444 of 1,887,389 faces: 7,385 on the wall inside the patch (1.05 m2) and 16,059 behind the wall (2.39 m2, up to 1.69 m behind). 137 faces behind the wall were kept because they were seen from elsewhere.

WHITE PIXELS from keyframe viewpoints (common/cmpv.py; split by python white.py):
| Capture | Views | Before | Mirror fix only | Backdrop only | Both |
| LAB | 154 | 0.093 % (cmpv prints 0.09) | 0.093 % | 0.008 % | 0.008 % (cmpv prints 0.01) |
| CORRIDOR | 153 | 2.382 % | 2.382 % | 0.011 % | 0.011 % |
LAB views 1776 and 1790: 0.3 % before, 0.0 % after. The mirror fix does not move the whole-capture number; the backdrop does.

SHARED METRICS, LAB, original mesh vs out_lab/mesh_fixed.ply (python metrics.py LAB out_lab):
- violation_rate 1.12 % -> 1.10 % with the default 200,000-vertex sample. On all vertices (python metrics_full.py LAB out_lab) it is 1.11 % -> 1.12 %, so effectively unchanged.
- components: pieces 3165 -> 3129, small pieces 3075 -> 3042, small area 1.12 % -> 1.11 %.
- Drift metric: not affected, poses were not changed.

## 돌리는 법

cd <SCRATCH>/vt2/mirror
PY="<PYTHON>"
LAB="<SCRATCH>/lab/base"
COR="<SCRATCH>/fill/base_inmun4"

Detect + repair + backdrop (writes result.json, backdrop.npz, visual_drop.npy, sheet_000.npz/.jpg, refine_000.png, mesh_fixed.ply):
  PYTHONUTF8=1 "$PY" -u fix.py "$LAB" out_lab      (about 20-25 s)
  PYTHONUTF8=1 "$PY" -u fix.py "$COR" out_cor      (about 3.4 min)

List every proposal with scores only:
  PYTHONUTF8=1 "$PY" -u detect.py "$LAB" lab 1     (15-25 s; last argument = keyframe step)
  PYTHONUTF8=1 "$PY" summ.py props_lab.json 20

Before/after pictures and white % with the shared tool:
  PYTHONUTF8=1 "$PY" ../common/cmpv.py "$LAB" out_lab cmp_lab_1776_1790.png 1776 1790
  PYTHONUTF8=1 "$PY" ../common/cmpv.py "$COR" out_cor cmp_cor.png n=4

Close-ups (photo | before | mirror fix | mirror fix + backdrop):
  PYTHONUTF8=1 "$PY" render.py "$LAB" out_lab close_lab_a.png 1776 1790 1060 50 279

White % split, shared metrics, plan view:
  PYTHONUTF8=1 "$PY" white.py "$LAB" out_lab
  PYTHONUTF8=1 "$PY" -u metrics.py LAB out_lab          (about 1 min)
  PYTHONUTF8=1 "$PY" -u metrics_full.py LAB out_lab
  PYTHONUTF8=1 "$PY" topview.py "$LAB" out_lab top_lab.png

## 알려진 문제

I overwrote a file from an earlier attempt, and it is not recoverable. The folder already held an earlier attempt at this same step (files timed 00:41-01:37: mirror.py, evalm.py, photo_sym.py, dbg_grow.py, shared_metrics.py, lab_out/, cor_out/, lab_step2-4/, several PNGs). I did not list the folder before writing, and my first write replaced its helper module mir.py with my own module of the same name. The earlier mirror.py and evalm.py call mir.setup, mir.observe, mir.evidence and mir.debug_png, so they no longer run as they are. Its outputs and pictures are untouched, and I changed nothing else of it.

Limits of the evidence:
- The depth evidence for the LAB mirror is thin: 18 of 1999 keyframes, 1190 points. The confidence filter already discards 59 % of the looks at the mirror.
- 99 % of that evidence is the perpendicular side wall, which depth alone cannot tell from an opening. The decision therefore rests on the photo test plus enclosure.
- Detection survives every 4th keyframe, right at the 5-keyframe minimum, and is lost at every 8th. A short single-pass capture of a mirror may not be detected.
- The depth and photo tests are not safe on their own: one CORRIDOR alcove passes both and is rejected only by enclosure and floor contact. On LAB with every 4th keyframe, a non-enclosed region scored photo correlation 0.92 (control 0.74).
- Thresholds were chosen on this one mirror. There is no second mirror capture to validate them, and no CORRIDOR region came close enough to test the glass path.
- If reliability matters, the smallest manual alternative is one tap on the mirror in the app (a keyframe plus a pixel). The photo-edge refinement, phantom removal and patch already work from such a seed.

What the pictures show (cmp_lab_1776_1790.png and close_lab_a.png, views 1776, 1790, 1060, 50, 279):
- Before: the mirror is a blurred brown blob with a ragged white hole at the bottom. After: a crisp rectangular mirror at the right place and size.
- The reflection is frozen from keyframe 279 (blinds, window sill, a spray can). From the oblique view 1060 the real mirror shows white wall and shelf, so the patch content is wrong there, though it still reads as a mirror.
- The patch is much sharper than the blurred scan around it.
- In view 1790 the patch sits about 10 px (at 800 px width) right of the mirror in the photo, from pose differences between passes.
- In the close view 279 a thin white sliver shows along the right edge of the patch.
- The patch carries about 3 cm of photographed wall around the mirror; a faint brightness step against the scan wall is visible close up.

What did not improve or is unverified:
- The shared metrics do not register this fix (violation rate about 1.1 % before and after). Phantom geometry behind a wall is not "seen through", so that metric does not count it. The evidence for the removal is the 2.39 m2 count and the plan view in top_lab.png.
- The white-pixel gain is entirely the backdrop. On CORRIDOR the ceiling cap shows as flat grey patches that differ from the real ceiling (cmp_cor.png).
- The phantom rule assumes nothing real lies behind the mirror wall unless 2 or more keyframes saw it from elsewhere. This was not tested on a mirror with a scanned room behind it.
- Round or framed mirrors and mirrors on non-vertical surfaces are untested. The edge refinement assumes an axis-aligned rectangle.
- Nothing was exported back into the USD bundle; the output is in the vt/cmpv file format plus mesh_fixed.ply without the patch.

## 따로 검증한 결과

**확인됨: False**

다시 잰 것:

Every headline number reproduces, and the mirror repair itself holds up. I am still returning confirmed=false, because the pictures show damage the report did not mention (see regressions).

**Re-run of its code** (into `verify/out_lab` and `verify/out_cor`)
- LAB: 18 proposals, 1 mirror, 0 glass, 23,444 of 1,887,389 faces removed, photo 279, patch x 2.655-3.349 m, z 0.912-1.910 m, mirror size 0.634 x 0.938 m. The removal mask, patch, texture, backdrop and all region scores are identical to the saved outputs.
- CORRIDOR: 178 proposals, 0 mirrors, 0 glass, 0 faces removed, identical to the saved result. 0 of 178 pass size + enclosure + off-floor; 9 pass the depth test, 4 the photo test, 1 both.
- LAB: 2 of 18 pass size + enclosure + off-floor, as claimed.
- Dropping any single test still gives exactly 1 mirror on LAB and 0 on CORRIDOR.

**Shared metrics on its saved `mesh_fixed.ply`** (LAB, `s2c`)
| Metric | Before | After |
|---|---|---|
| violation_rate, default sample | 1.12 % | 1.10 % |
| violation_rate, seed=1 | 1.12 % | 1.11 % |
| violation_rate, all vertices | 1.11 % | 1.12 % |
| pieces | 3165 | 3129 |
| small pieces | 3075 | 3042 |
| small area | 1.12 % | 1.11 % |

- `mesh_fixed.ply` is exactly `mesh_raw.ply` minus the dropped faces; kept faces are untouched.
- Poses: this step changes none and there is no `poses.npy`. `P_fix` is rigid (rotation error 2e-15, determinant 1).
- Baseline drift reproduces: short 0.88 cm, long 4.76 cm, ratio 5.41. With seed=1, step=5: 0.84 / 3.96 / 4.71.

**White pixels** (my own loop, same sampling as `cmpv`)
| Capture | Views | Before | Mirror fix only | Backdrop only | Both |
|---|---|---|---|---|---|
| LAB | 154 | 0.093 % | 0.093 % | 0.008 % | 0.008 % |
| CORRIDOR | 153 | 2.382 % | 2.382 % | 0.011 % | 0.011 % |

LAB views 1776 and 1790: 0.31 % and 0.33 % before, 0.00 % after.

**Independent check of the mirror evidence** (my own code, not `mir.py`)
- 48 of 1999 keyframes look at the mirror glass: 24.3 % measure the wall, 13.5 % measure behind it, 55.4 % have no depth (report: 20.1 / 14.7 / 59.4).
- 1004 behind-wall points from 18 keyframes, median 0.75 m behind (report: 1190 / 18 / 0.76 m).
- Reflected points within 6 cm of the scan in front: 85.1 %; within 10 cm: 94.9 % (report: 82.7 / 94.8).
- Reflecting across a plane shifted by 20 cm still gives 80.8 % within 6 cm, which confirms the report's own caveat that the depth test is nearly uninformative here.
- Photo correlation, my version: median 0.645 over 30 keyframes (report: 0.70 over 23). Up-down flipped control: -0.08. Left-right flipped control: 0.46.
- No camera is ever behind the mirror wall, so everything removed there was only seen from the front.
- Removed faces: 3.44 m2 in total, none more than 1.5 cm in front of the patch plane, up to 1.69 m behind.

**Sensitivity** (its detector, keyframe subsets it did not try)
- Every 2nd keyframe, both offsets: found. Its reported 698 points / 11 keyframes / 0.82 / 0.71 reproduce.
- Every 3rd keyframe, all 3 offsets: found.
- Every 4th keyframe: found at offsets 0, 1 and 2, each exactly at the 5-keyframe minimum (447 / 5 / 0.83 / 0.60 reproduces at offset 0). Not found at offset 3, where only 1 keyframe has depth behind the wall.
- Every 8th keyframe: no proposal at the mirror, as reported.
- No false mirror in any subset.

**Fairness**
- Same inputs and same poses for before and after; baseline reproduced.
- Its close-up at view 279 is the texture source photo, so it is not independent evidence. Views 1776, 1790, 1060 and 50 are independent.

My scripts and pictures are in `<SCRATCH>/vt2/mirror/verify` (`v1.py` to `v11.py`; pictures `my_room.png`, `my_room2.png`, `my_mirror.png`, `my_close.png`, `my_holes.png`, `my_cor.png`, `tex.png`).

새로 망가진 것:

**What I looked at**
- LAB: views 0, 1446, 1650, 1032, 1919, 447, plus mirror views it did not show (40, 905, 1069, 1727, 1765, 685, 690).
- CORRIDOR: views 40, 720, 200, 1300.
- A scan of every 5th LAB keyframe (400 views) for any pixel changed outside the patch.

**LAB: no real object is missing**
- The mirror patch is the right size and place, with a plausible reflection (views 1446, 1765, 1069, 0).
- Views 1650, 1032, 1919 and 447 are unchanged apart from small holes filled by the backdrop.
- The backdrop hides almost no visible scan on LAB (0.019 % of pixels, and that is the phantom geometry behind the mirror).

**Damage the report did not mention**
1. **CORRIDOR, backdrop wall covers real scanned surfaces at the stairwell.**
   - From the keyframe viewpoints, 0.51 % of all pixels that showed scan are now hidden behind the backdrop.
   - 22 of 191 views lose more than 1 %, 5 views more than 5 %, worst is view 40 at 11.9 %.
   - In views 40 and 720 the photographed white stairwell wall and part of the handrail are replaced by a dark grey-brown streaked curtain, 1.1-1.8 m in front of the real wall (`my_cor.png`).
   - The report's corridor picture (views 60, 528, 995, 1463) does not include the stairwell; it only mentions grey ceiling patches.
   - So the 2.382 % -> 0.011 % white-pixel gain on CORRIDOR is partly bought by hiding correct geometry. This comes from the unchanged shared `vt.backdrop`, not from the mirror code.
2. **LAB, the mirror fix alone opens new white holes beside the bookshelf in close oblique views.**
   - Removing the phantom geometry also removes blobs that happened to plug a gap.
   - View 685 gains 1.4 % white, view 690 gains 1.0 %; views 905, 1060 and 1070 gain a little. That is 5 of 400 views (`my_holes.png`).
   - The whole-capture number does not show it, because the patch closes the mirror hole elsewhere. The holes disappear once the backdrop is on.

**Smaller points**
- At grazing angle (view 685) the frozen reflection shows stretched blinds where the real mirror shows white wall. This is the same defect the report admits for view 1060.
- In view 1446 (7 m away, a later pass) the patch sits about half a mirror-width right of the mirror in the photo. The scan itself has the same offset, so this is pose drift, not a patch error.
- "7,385 faces on the wall inside the patch (1.05 m2)" is loosely worded: about 2,400 of the faces inside the outline are more than 6 cm behind the wall. The totals are right.
- The left-right flipped control is weak: horizontal blind stripes look the same flipped, and my version of it scores 0.46, above the detector's own 0.45 threshold. The up-down flip (-0.08) is the meaningful control.
- "Survives every 4th keyframe" holds for 3 of 4 offsets; it fails at offset 3.

권고:

**Adopt with changes.**

**Keep: the mirror detector and repair.**
- It finds the one LAB mirror and nothing else, in every keyframe subset I tried, and gives zero mirrors and zero glass on CORRIDOR even with any single test dropped.
- The repair looks right from viewpoints the author did not show, and no real object is removed.
- It is the team's own rule, tuned on one mirror, and should be described that way.

**Changes before relying on it**
1. **Do not count the CORRIDOR white-pixel gain as a win until the backdrop is fixed.** It hides real scanned stairwell wall (up to 11.9 % of a view). A backdrop wall segment should be skipped or pushed back wherever scan surface exists behind it from the keyframe viewpoints. This is a fix to the shared backdrop, separate from the mirror work.
2. **Always ship the mirror fix together with the backdrop.** On its own, the phantom removal opens holes beside the bookshelf (up to 1.4 % of a view).
3. **Treat detection as best-effort and add the one-tap manual mark in the app as the fallback.**
   - The evidence is thin: 18 of 1999 keyframes carry depth behind the wall.
   - The 5-keyframe minimum is met exactly at every 4th keyframe, and missed at one of the four offsets.
   - The depth test barely discriminates on this mirror, so the decision rests on enclosure plus the photo test.
4. **Replace or supplement the left-right flipped control with an up-down flip or a shifted-region control.** The left-right one is nearly blind to horizontal stripes.
5. **Still untested:** a second mirror, a mirror with a scanned room behind its wall (the removal rule would delete that geometry inside the patch outline), a real glass region reaching the "glass" label, and export back into the USD bundle.

The shared metrics (violation rate, components, drift) do not move with this step and cannot be used to judge it.
