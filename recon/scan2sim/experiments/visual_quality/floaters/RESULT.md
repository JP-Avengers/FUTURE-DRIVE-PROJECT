# 떠 있는 조각 지우기 — 결과

엔진에 연결 안 됨. 시험 자료(촬영본 · 그림 · 메쉬)는 저장소에 없음. 아래 `<SCRATCH>` `<REPO>` `<PYTHON>` 은 작업한 PC 의 경로를 지운 자리표.

**상태(만든 쪽 보고): partial**

아래는 에이전트 보고 원문(영어)이다.

## 무엇을 만들었나

I built clean() with the three-step recipe, each step switchable. It reads the mesh in the map frame and writes clean.ply, removed.ply (debug), review.ply, stats.json and the floor and ceiling fields. Before using the floor I checked it against the data: it is a local height field. On LAB it has a 0.14 degree tilt, matches the engine's own ground.npz to 1.0 cm standard deviation (max 6 cm), and 69% of up-facing vertices lie within +-2 cm of it. On CORRIDOR 89% lie within +-2 cm. The ceiling is detected as per-cell strong down-facing layers at least 1.8 m above the floor, so the two ceiling levels in the lab work (98.8% of those vertices are within 8 cm of a layer). Walls are 14 vertical planes from seeded RANSAC with finite extent.

It does what was asked, with a real but small effect, and it fails one visual criterion. The violation rate and the small-piece count both go down. But on LAB the recipe as specified deletes one recognisable object: a 29 cm, 1080-triangle piece of a blue box on the bookshelf. A tightened variant (small pieces under 500 triangles instead of 2000) does not delete it.

What the cleanup does:
- Floating debris is not the main source of the violations. Only 962 of 10735 violating LAB vertices (9%) sit in the deleted pieces. The other 91% are in the large pieces (violation rate 0.88% there), which is the drift-doubled surfaces that a delete rule cannot fix.
- The deleted pieces are the right kind of thing. 20.8% of their vertices are seen through, against 1.1% for the whole mesh.
- The support veto separates real from junk. Surviving small pieces that are supported by floor, ceiling or wall have 0.0 to 0.75% violation. The mid-size unsupported pieces that go to review have 22.8% (LAB) and 12.4% (CORRIDOR).
- Visible difference is small. Over 4 LAB viewpoints the before and after renders differ in 0.07 to 0.62% of pixels; over 4 CORRIDOR viewpoints, 0.00 to 0.32%.
- The deleted LAB pieces are mostly cm-scale shards in front of walls, blinds and window glass. On CORRIDOR they are scraps on lift doors and stairs.

The engine's existing rule (float_h_m 0.3, under 20000 triangles) on the same LAB mesh deletes real furniture. Pictures show it removing the black monitor at viewpoint 79 and a 134x32x174 cm block of window blind (12714 triangles). It also removes a 208 cm door-side strip, a 40 cm shelf box and shelf contents. Only 3.8% of its deleted vertices are seen through.

## 잰 숫자

LAB (recipe as specified, all steps)
- Command: python run_clean.py lab; python measure.py lab out_lab; python analyse.py lab out_lab.
- s2c.components: pieces 3165 -> 2747; small pieces (under 200 triangles) 3075 -> 2659; small area 1.12 -> 0.99 %.
- s2c.violation_rate (200k-vertex sample): 1.12 -> 1.02 %. Paired on all vertices: 1.109 -> 1.015 % (10735 -> 9773 violating vertices; 962 of them were in the deleted pieces).
- Deleted: 418 components (292 by step 1, 126 by step 2), 6158 triangles = 0.326 % of triangles, 0.194 % of area. Review mesh: 11 components, 7782 triangles. The 2 % cap was not hit.
- Retention check by re-clustering removed.ply: max triangles 1080, max bbox side 0.287 m, so the size limits hold. One removed piece is a real box fragment (1080 triangles, 28.7 cm, 34 % of its vertices seen through).
- Violation rate by category: deleted 20.8 %; kept small, floor 0.0 %; ceiling 0.09 %; wall 0.75 %; kept small, supported via touching or resting on another piece 5.39 %; review 22.75 %; large pieces 0.88 %.

LAB variants (python sweep.py lab, sweep_lab.json). Columns: deleted triangles %, largest removed piece (triangles / cm), small pieces after, paired violation after (before 1.109 %), violation rate of removed vertices.
- A recipe: 0.326 %, 1080 / 28.7, 2659, 1.015 %, 20.8 %.
- B step 1 only: 0.118 %, 44 / 8, 2783, 1.104 %, 3.7 %.
- C step 1 with only pieces of 200+ triangles counting as neighbours: 0.433 %, 60 / 9.4, 2136, 1.080 %, 5.1 %.
- D steps 1+2 with small pieces under 500 triangles (tightened): 0.267 %, 226 / 23, 2661, 1.034 %, 18.9 %.
- E steps 1+2 with under 200 triangles and side under 0.2 m: 0.211 %, 179 / 19.9, 2677, 1.060 %, 15.0 %.
- F steps 1+2, step 1 ignoring tiny neighbours: 0.648 %, 1080 / 28.7, 2099, 0.995 %, 12.6 %.

CORRIDOR (recipe)
- components: pieces 12476 -> 11483; small pieces 12304 -> 11314.
- Violation: 0.02 -> 0.03 % (200k sample); paired 0.031 -> 0.029 %. The metric is near zero here, so this is a regression check only, not evidence of benefit.
- Deleted: 993 components, 10208 triangles = 0.172 % of triangles, 0.075 % of area; largest removed piece 387 triangles / 27.4 cm. Review: 8 components.
- Picture differences at viewpoints 100, 500, 900, 1300: 0.13, 0.32, 0.00, 0.015 % of pixels.

Engine rule (python engine_rule.py lab / cor)
- LAB: 2125 components, 87334 triangles = 4.63 % of triangles, 3.59 % of area; 41 deleted pieces over 300 triangles; 5 over 2000. Deleted vertices seen through: 3.8 %. Pixels changed at the 4 viewpoints: 3.7, 2.5, 0.6, 2.2 %.
- CORRIDOR: 10108 components, 221782 triangles = 3.74 % of triangles, 2.58 % of area; ground none, z=0, as the engine does when there is no ground.npz. Deleted vertices seen through: 0.4 %.

## 돌리는 법

Working folder: <SCRATCH>/vt2/floaters
Python: PYTHONUTF8=1 "<PYTHON>"
Run each in order from that folder (about 75 s for LAB and 190 s for CORRIDOR, plus the measure scripts):
1. run_clean.py lab|cor : runs clean.clean(), writes out_lab/ or out_cor/.
2. verify_floor.py lab|cor and verify_ceil.py lab : floor and ceiling checks; needs the walls_<tag>.pkl that run_clean.py writes.
3. measure.py lab out_lab : s2c components and violation rate before/after, paired violation, retention check. Writes measure.json.
4. analyse.py lab out_lab : per-category violation rates and deleted-piece size table. Writes analysis.json.
5. sweep.py lab : the variant table (sweep_lab.json).
6. engine_rule.py lab|cor : engine rule, writes out_eng_<tag>/.
7. pics.py lab out_lab removed.ply [viewpoints] and pics.py lab out_eng_lab dropped.ply : before_after.png, removed_only.png, gallery.png. Env vars NTOP and NRND set how many of the largest and random removed pieces go in the gallery.
In code: from clean import clean; clean(mesh_in, out_dir, step1=True, step2=True, step3=True, small_tris=2000, small_side=0.3, ...) (step-1 limits tiny_diag/tiny_tris default to 0.10 m / 200).

## 알려진 문제

- PASS criterion not fully met. The violation rate and the small-piece count both drop, but the recipe as specified deletes one recognisable object on LAB: a 29 cm, 1080-triangle piece of a blue box on the bookshelf. It is the first tile of out_lab/gallery.png and leaves a visible hole. The support rule failed because the shelf under the box is missing from the mesh. The 500-triangle variant (D) avoids this, but its largest removed piece (226 triangles, 23 cm, 70 % of vertices seen through) still looks like debris. I did not make D the default, because the task fixed 2000 triangles.
- The effect is small: 0.33 % of triangles and 418 of 3165 pieces on LAB. About 87% of small pieces survive, because most are within 8 cm of a wall, ceiling or floor, or touch another piece.
- 91% of the seen-through vertices are in the large pieces, which a delete rule cannot fix. Fixing them needs better pose registration, not cleanup.
- Some surviving small pieces are probably still junk. The 967 supported only by contact or resting on another piece have 5.4% violation (38 of them are over 50% seen through). The 904 wall-plane-supported ones are 0.75%, and 7 are over 50% seen through. The wall rule (RANSAC planes with a 10 cm occupancy grid) is generous. The recipe wording "kept component" makes mid-size unsupported pieces (the review set) count as support for small neighbours, which also shelters some debris.
- Roughly 80% of deleted vertices (by triangle count) are not flagged as seen through, so I cannot confirm they were all errors. The gallery shows mostly cm-scale shards in front of walls, blinds and window glass. Pieces of 100+ triangles with 0% seen through (for example a few near the sink, whiteboard and blind wall) may be real thin surfaces.
- On CORRIDOR the metric is about 0.02 to 0.03% before and after, so there is no measurable benefit there; it only shows nothing broke.
- s2c.violation_rate uses a random 200k-vertex sample, so before and after are not exactly paired (1.12 to 1.02 versus 1.109 to 1.015 paired on all vertices). The paired figures are in measure.json.
- Not verified: variants B to F were not photographed, only measured. Gallery tiles show only the largest and a few random removed pieces, not all 418 or 993. The corridor wall planes are only 14 for a 74 m corridor, which is enough because the other support rules cover the rest. The corridor floor drifts by about 40 cm along its length, so a local floor field is required there; a single plane would be wrong.
- The engine-rule comparison uses the scene-frame ground from ground.npz on LAB; on CORRIDOR there is no ground.npz, so the engine behaviour with z=0 is reproduced, not a better floor.
- Run time: the floor, ceiling and wall detection dominates (about 60 s on LAB, 110 s on CORRIDOR). The fields are reusable through the fields= argument. The CORRIDOR job runs about 190 s in total.

## 따로 검증한 결과

아직 검증 전.
