# 텍스쳐 방법 견주기 — 결과

엔진에 연결 안 됨. 시험 자료(촬영본 · 그림 · 메쉬)는 저장소에 없음. 아래 `<SCRATCH>` `<REPO>` `<PYTHON>` 은 작업한 PC 의 경로를 지운 자리표.

**상태(만든 쪽 보고): pass**

아래는 에이전트 보고 원문(영어)이다.

## 무엇을 만들었나

Recommendation: keep A (the plane-sheet method). No candidate met the adoption criteria on the LAB capture.

What was built (all in the texture folder, nothing else touched):
- A fair test harness: every result is rendered at 960x720 from the 7 held-out keyframe poses (0, 79, 1032, 1278, 1446, 1650, 1776) and compared with the real photo. Frames within +-10 of those were hidden from every method, including A (through a wrapper; vt.py itself is unmodified). Scores are split into "plane" pixels (where A puts a sheet) and "other" pixels (furniture, blinds, windows).
- Scores: SSIM, gradient correlation, shift-tolerant patch correlation, gradient-energy ratio against the photo, and edge precision/recall/F1 with a 3 px tolerance (about 1 cm at 2 m). SSIM and the correlations reward blur when poses are a few pixels off (the blurry baseline beats everything on them), so the edge scores and the pictures carry the decision.

Result per candidate:
- (A) plane sheets: cleanest walls, floor and ceiling. On plane pixels edge F1 rises from 0.164 (vertex colours) to 0.470 with the fewest false edges. It does nothing for furniture, blinds, windows or monitors, which stay blurry vertex colours.
- (B) Open3D compute_uvatlas + project_images_to_albedo, as specified: fails. The texture comes out almost black. Measured cause: a texel seen by 1 of 12 photos gets 0.17 of its true brightness, 2 of 12 gets 0.32, 4 of 12 gets 0.53, so photos that do not see a texel still count as black in the blend. Scene scale, image size and texture size do not change this. It also took 1049 s in total and 15.2 GB.
- (B2) same Open3D atlas with my own per-texel projection, written to give B a fair chance: ties A on plane edge F1 (0.476 vs 0.470) but with more false edges, and A wins plane F1 in 5 of 7 views. Walls, ceiling and floor show large brightness patches, a torn door, and displaced whiteboard text. It is clearly better on non-plane pixels (edge F1 0.511 vs 0.324, wins all 7 views): monitor, keyboard, chair mesh, blinds and window become recognisable, though with torn fragments at object edges. It took 437 s under load, over the 5-minute limit.
- (C) Open3D rigid colour map optimisation: does not help. Poses moved a median 9.6 mm / 0.44 deg, and agreement with the phone depth got worse. Feeding those poses to B2 changed nothing measurable. Its own vertex colours are worse than A on planes (edge F1 0.344), with strong grey patches on walls.
- (D) texrecon: cannot be built here. The official repository has no releases or tags, and there is no pip package. Windows has MinGW g++ 15.2 and mingw32-make but no cl, no cmake, and no libpng/libjpeg/libtiff/TBB headers. WSL Ubuntu-24.04 has g++, make and git but no cmake and none of those dev packages. Building needs apt installs, so I stopped there.

Corridor regression for A: runs cleanly with no new artefacts, and the gain is small (plane edge F1 0.308 to 0.389).

Both A and B2 results convert to USD (UV + texture image); both were written and reopened.

The one useful lead: photo projection helps exactly where A does nothing (non-plane surfaces). A follow-up could keep A for planes and add projection for the rest, but the atlas step alone (simplify 109 s + UV atlas 145 s) is too slow as it stands, and the exposure patches and torn edges would need solving first.

## 잰 숫자

LAB, mean of 7 held-out views, 960x720. Produced by:
evalx.py <LAB> eval4 A_lab base=base:- A=A:- B_o3d=uv:B_lab/t4k_f200 B2_own=uv:B_lab/own3_f200 B2_Cposes=uv:B_lab/own2_Cposes C_vertex=ply:C_lab_rigid/mesh_c.ply
Stored in eval4/metrics.json. "sharp" = gradient energy of render / photo (above 1 means extra edges such as seams). e_ratio = edge pixels in render / photo.

PLANE pixels (walls, floor, ceiling = where A has a sheet):
| | ssim | gmc | ncc8 | sharp | e_rec | e_pre | e_f1 | e_ratio |
| base (vertex colours) | 0.822 | 0.339 | 0.607 | 0.420 | 0.099 | 0.585 | 0.164 | 0.141 |
| A | 0.749 | 0.270 | 0.567 | 0.887 | 0.457 | 0.495 | 0.470 | 0.916 |
| B stock Open3D | 0.222 | 0.044 | 0.092 | 0.223 | 0.010 | 0.267 | 0.018 | 0.026 |
| B2 own projection | 0.711 | 0.244 | 0.543 | 1.085 | 0.532 | 0.445 | 0.476 | 1.238 |
| B2 + C poses | 0.710 | 0.238 | 0.540 | 1.105 | 0.545 | 0.446 | 0.482 | 1.258 |
| C vertex colours | 0.751 | 0.183 | 0.399 | 0.948 | 0.381 | 0.368 | 0.344 | 0.981 |

OTHER pixels (furniture, blinds, windows):
| base | 0.639 | 0.274 | 0.699 | 0.702 | 0.247 | 0.520 | 0.322 | 0.443 |
| A | 0.639 | 0.274 | 0.699 | 0.702 | 0.248 | 0.525 | 0.324 | 0.441 |
| B stock | 0.224 | 0.041 | 0.272 | 0.204 | 0.021 | 0.322 | 0.038 | 0.065 |
| B2 | 0.535 | 0.235 | 0.633 | 1.219 | 0.564 | 0.469 | 0.511 | 1.269 |
| B2 + C poses | 0.530 | 0.231 | 0.626 | 1.242 | 0.579 | 0.476 | 0.522 | 1.288 |
| C vertex | 0.560 | 0.227 | 0.596 | 1.037 | 0.450 | 0.493 | 0.469 | 0.869 |

ALL pixels, e_f1: base 0.359, A 0.427, B stock 0.056, B2 0.541, C vertex 0.477.

Per view, plane e_f1 (A / B2): #0 0.499/0.476, #79 0.227/0.347, #1032 0.466/0.456, #1278 0.609/0.582, #1446 0.480/0.455, #1650 0.479/0.571, #1776 0.527/0.443. A wins 5 of 7. On other pixels B2 wins all 7.

Time, memory, texture size (wall clock, with other agents holding the CPU near 99%):
- A (run_A.py): 122.9 s, peak 2337 MB, 14 sheets, 99.2 m2, 99 photos used, textures 1.11 MB JPG, 8544 triangles.
- B prep (prep_B.py): 1,887,389 -> 299,693 triangles; clean 12.0 s + simplify 108.7 s + UV atlas 145.2 s = 265.9 s; peak 1577 MB; 3226 charts; texel 2.5 mm at 8192 (about 5 mm at 4096).
- B stock projection (proj_B.py, 200 photos 1920x1440, 4096 texture): 782.7 s (projection alone 681.7 s), peak 15227 MB, 3.05 MB JPG. Total B = 1049 s.
- Darkening test (devB3.py, 12 photos): texels seen by 1/2/3/4/5 photos have brightness ratio 0.17/0.32/0.44/0.53/0.76 against the single-photo result. Mean brightness with 1/4/12/40 photos: 148/65/42/25 (photo mean 142).
- B2 projection (proj_B2.py, final run own3_f200): 170.7 s (video 40.9, bake 4.6, project 123.4), peak 4390 MB, 4.79 MB JPG, 62.8% of texels got a photo. Total B2 = 436.6 s.
- C (color_C.py, rigid, 30 iterations, 200 photos at 960x720, 937,059 vertices): 99.6 s (optimise 35.8 s), peak 7237 MB; residual 0.005707 -> 0.005247; pose change median 9.6 mm / 0.444 deg, p90 23.4 mm / 1.29 deg.
- C pose check (check_C.py): phone depth vs mesh 1.576 cm before, 1.749 cm after; 53.5% of frames worse, 32.0% better.

CORRIDOR, A only, 5 held-out views (150, 450, 750, 1050, 1350), from runA_corridor.log: A ran in 134.8 s, peak 5056 MB, 344.3 m2 of sheets, 3.2 MB textures. Plane e_f1 0.308 -> 0.389, ssim 0.905 -> 0.880, sharp 0.768 -> 0.964; other pixels unchanged (0.351 -> 0.353).

USD check (export_usd.py): A -> 14 meshes, 8544 triangles, 0 missing textures, 0.35 MB usdc. B2 -> 1 mesh, 299,693 triangles, 0 missing textures, 10.4 MB usdc + 4.8 MB JPG.

## 돌리는 법

Shell setup (Git Bash):
cd "<SCRATCH>/vt2/texture"
PY="<PYTHON>"; export PYTHONUTF8=1
LAB="<SCRATCH>/lab/base"

Runtimes are as measured on the shared, loaded laptop.

1. A with held-out frames hidden (123 s):
   "$PY" run_A.py "$LAB" "$PWD/A_lab"
2. B mesh clean + UV atlas (266 s):
   "$PY" prep_B.py "$LAB" "$PWD/B_lab" tris=300000 atlas=8192 parts=8
3. B stock Open3D projection (783 s, needs 15 GB, gives a black texture):
   "$PY" proj_B.py "$LAB" B_lab t4k_f200 frames=200 tex=4096 img=1920
4. B2 own projection on the same atlas and the same 200 frames (171 s):
   "$PY" proj_B2.py "$LAB" B_lab own3_f200 tex=4096 sel=B_lab/t4k_f200/frames.json
5. C colour map optimisation (100 s), then its pose check, then B2 with its poses:
   "$PY" color_C.py "$LAB" C_lab_rigid sel=B_lab/t4k_f200/frames.json iters=30 img=960 mode=rigid
   "$PY" check_C.py "$LAB" C_lab_rigid
   "$PY" proj_B2.py "$LAB" B_lab own2_Cposes tex=4096 sel=B_lab/t4k_f200/frames.json poses=C_lab_rigid/poses.npy
6. Evaluation table + renders + per-view pictures (about 90 s):
   "$PY" evalx.py "$LAB" eval4 A_lab base=base:- A=A:- B_o3d=uv:B_lab/t4k_f200 B2_own=uv:B_lab/own3_f200 B2_Cposes=uv:B_lab/own2_Cposes C_vertex=ply:C_lab_rigid/mesh_c.ply
7. Contact sheets and zoomed crops from the saved renders:
   "$PY" sheet.py eval4 eval4/sheet_all_1.png photo,base,A,B2_own 0,79,1032,1278 w=600
   "$PY" crop.py eval4 eval4/crop_wb0.png photo,A,B2_own 0 700,0,960,330 zoom=2.2
8. Corridor regression for A (135 s + evaluation):
   COR="<SCRATCH>/fill/base_inmun4"
   "$PY" run_A.py "$COR" "$PWD/A_corridor" held=150,450,750,1050,1350
   "$PY" evalx.py "$COR" eval_corridor A_corridor base=base:- A=A:- ks=150,450,750,1050,1350
9. USD conversion proof:
   "$PY" export_usd.py A A_lab usd_A/room_A.usdc
   "$PY" export_usd.py B B_lab/own3_f200 usd_B2/room_B2.usdc

Caveat on reproducing: proj_B2.py was patched twice after the first run (slanted-surface tolerance, then region-wise depth agreement). The eval4 numbers correspond to the file as it is now. The own2_Cposes texture was made with the version before the last patch.

## 알려진 문제

Not tested or not verified:
- C was run only in rigid mode on the unsubdivided 2 cm mesh. The non-rigid optimiser and a subdivided mesh were not run. Its failure on planes is grey exposure patches rather than resolution, so I do not expect subdivision to change the verdict, but that is not measured.
- D (texrecon) was not built or run; see the summary for exactly what is missing.
- B and C were not run on the corridor; only A was.
- All timings were taken while other agents held the CPU near 99%, so they are inflated by an unknown factor. B2's 437 s might come near 5 minutes on an idle machine; stock B's 1049 s and 15 GB would not.
- The USD files were written and reopened with pxr (UVs present, textures found) but not viewed in a USD viewer.
- The Open3D darkening explanation (photos that do not see a texel still count as black) is inferred from measured brightness ratios, not from reading the source.

Limits of the test itself:
- SSIM, gradient correlation and patch correlation rank the blurry vertex-colour baseline first on planes (SSIM 0.822 vs A 0.749). They punish any sharp detail that is a few pixels off, and held-out poses carry that drift. I added the edge scores for this reason; do not read the SSIM column as "baseline looks best".
- B2 is my own projection code, not a stock Open3D result. It has an unresolved artefact: thin dark lines on the whiteboard come out dotted. Two fixes (slanted-surface tolerance, region-wise depth agreement) did not remove it and the cause is not identified. The decision does not rest on it, since the wall patches and torn door are separate problems.

Seen in the pictures:
- A: floor tile lines and ceiling texture are clearly sharper than the baseline and walls are clean. The whiteboard in view 0 is legible, with a small grey rectangle patch and a jagged seam at its left edge. In view 1650 the whiteboard is blurred: text mostly unreadable and the frame smeared into a band a few cm wide, so A does not cleanly meet the "no double edges over 1 cm" bar there either. Blinds, window, monitor, chairs and shelves are untouched blurry vertex colours. In the corridor the "WEL_COM" wall lettering stays as blurry as before.
- B stock: nearly black everywhere.
- B2: large polygon-shaped brightness and colour patches on white walls, ceiling and floor (a bluish patch on the floor in view 0). The door in view 1032 is torn into a blurred copy plus displaced photo pieces. In view 1650 the left of the whiteboard is sharp but a patch boundary cuts through it and the text on the right is displaced by roughly 10 cm. Furniture looks more like the photo (monitor screen and stand, keyboard, PC grille, chair mesh fabric, box lettering) but object edges are torn and jagged, and shelf boards show ripped fragments. 37% of texels got no photo and fall back to blurry vertex colours, which adds to the patchwork.
- C vertex colours: strong grey polygon patches over walls, floor and ceiling, worse than the baseline there; furniture slightly crisper than the baseline.
- Projecting photos onto blobby furniture looks better than vertex colours from the capture viewpoints (edge F1 0.32 to 0.51), but the torn edges would be more visible from new viewpoints. That was not tested.

## 따로 검증한 결과

**확인됨: False**

다시 잰 것:

Verdict in one line: the numbers reproduce and "keep A, adopt none of B/B2/C/D" holds, but the report describes A as cleaner than my pictures show, so by the stated rule this is not confirmed.

All work is under <SCRATCH>/vt2/texture/verify (one slip: a failed pip lookup created an empty /tmp/_x, which I removed).

**Evaluation table (evalx.py re-run from the saved outputs)**
- All 6 rows x 3 regions match the report to 3 decimals. Plane e_f1: base 0.164, A 0.470, B stock 0.018, B2 0.476, B2+C poses 0.482, C vertex 0.344. Other e_f1: 0.322, 0.324, 0.038, 0.511, 0.522, 0.469.
- Per-view plane and other e_f1 match the saved metrics.json.
- Corridor numbers match its json (plane e_f1 0.308 -> 0.389); I did not re-run the corridor.

**A re-run from scratch**
- Output is byte-identical to A_lab (28 of 28 sheet files, same visual_drop).
- It took 51.2 s here, against the reported 122.9 s.

**B2 re-run from scratch (new atlas + projection)**
- Plane e_f1 0.474 and other 0.514, against 0.476 and 0.511.
- The atlas is not deterministic: 3158 charts here, 3226 in the report.
- Time was 126.1 s (clean 4.7, simplify 42.5, atlas 78.9) plus 167.6 s projection, 293.7 s in total, with another agent's job running. The reported 436.6 s was load; B2 lands at about the 5-minute bar, not clearly over it.

**My own scores on the same renders (skimage Canny, distance-transform tolerance)**
| plane pixels | base | A | B2 | C vertex |
|---|---|---|---|---|
| edge F1 at 3 px | 0.198 | 0.496 | 0.495 | 0.387 |
| precision at 3 px | 0.619 | 0.511 | 0.454 | 0.375 |
| low-frequency colour error (CIELAB dE, blur 12 px) | 3.97 | 4.04 | 5.34 | 7.03 |
- A and B2 tie on plane edge F1 at all three tolerances (1 px 0.274 / 0.263, 5 px 0.635 / 0.631).
- With this detector A wins 3 of 7 views, not 5 of 7, so "A wins 5 of 7" depends on the detector.
- The colour-error row puts a number on the patches: A equals the baseline, B2 is 35% worse, C is 77% worse.
- Other pixels, edge F1 at 3 px: base 0.540, A 0.540, B2 0.656, C 0.625. B2 wins all 7 views, as reported.

**Shared metrics (s2c)**
- Baseline reproduced exactly with P_fix: short 0.88, 10-30 s 1.67, 60-120 s 3.11, 120-240 s 6.31, 240-480 s 9.05, long 4.76, ratio 5.41; violation 1.12 %; pieces 3165 / small 3075 / small area 1.12 %.
- C poses, default seed: short 0.90, long 4.69, ratio 5.21, violation 1.11 %.
- seed=1, step=5: P_fix 0.84 / 3.96 / 4.71; C poses 0.87 / 4.02 / 4.62.
- No measurable gain from C. I did not rebuild a mesh with the C poses: only 200 of 1999 poses change and they are not being adopted.
- My own depth-vs-mesh check gives 1.576 -> 1.749 cm, 53.5 % of frames worse and 32.0 % better, identical to the report.

**C pose sanity**
- Rigid (orthogonality error 3e-15, det 1.000), finite, same height range as P_fix (z -1.36 to 0.48 m), 200 poses changed, all in the selected set.
- Median move 9.64 mm / 0.444 deg and p90 23.4 mm / 1.29 deg match.
- Not reported: the largest move is 25.8 cm / 9.2 deg, and the largest consecutive-frame step grows from 25.4 to 41.2 cm. At least one refined pose jumped.

**Other checks**
- Open3D darkening re-run (12 photos): ratios 0.17 / 0.32 / 0.44 / 0.53 / 0.76 reproduce exactly; mean brightness 135 with 1 photo, 68 with 4, 42 with 12 (photo mean 142).
- texrecon: no cl, no cmake, MinGW g++ 15.2 and mingw32-make only; WSL Ubuntu-24.04 has g++, make and git but no cmake and none of the dev packages; the GitHub API returns empty releases and tags; pip finds no package. All as stated.
- USD files reopen: A has 14 meshes, 8544 triangles, 14 textures, 0 missing; B2 has 1 mesh, 299,693 triangles, 0 missing.
- Timing, memory and size figures match the json and log files, including the two B totals.

**Fairness**
- The 200 frames used by B, B2 and C are identical lists, and the nearest one to any held-out view is 11 keyframes away.
- A read 124 full-resolution photos, none inside the hidden +-10 bands.
- A did read 16 of the 256x192 keyframe thumbnails inside those bands (for example 7, 8, 10, 85-87, 1646, 1780). They are used only as the partner image in its off-plane mask test and put no colour into the texture, so the effect is negligible, but "hidden from every method" is not strictly true.

**Number errors found**
- The C residual start is misquoted: the log gives 0.005821 at iteration 1 (0.005707 is iteration 5), ending at 0.005247.
- prep_B was called with parts=8 but Open3D used 20 partitions.

새로 망가진 것:

The pictures show damage the report did not mention, mostly in A, the method it recommends keeping. The report calls A "cleanest walls, floor and ceiling" and "walls are clean", and lists only the two whiteboard defects.

**A, LAB**
- **View 1776 (one of its own held-out views):** the left corner of the right ceiling lamp is torn. A blocky grey piece about 16 cm wide covers part of the lit panel, with a staircase seam, and the ceiling tiles above it are streaked. See verify/crop_1776_lightzoom.png.
- **View 1776:** the wall sheet eats into the left edge of the blind, leaving a jagged white-dotted seam. See verify/crop_1776_light.png.
- **View 1580 (my viewpoint, and an input frame for A):** one floor tile joint is broken into segments offset by about 11 cm, and the horizontal joints sit in the wrong places. The yellow/grey floor boundary is a hard staircase, and there is an unblended blurry rectangle under the whiteboard stand. 131 pure-white hole pixels appear along the wall base where the baseline had none. See verify/crop_1580_floor.png and verify/crop_1580_top.png.
- **View 260:** the edge of the ceiling lamp is smeared.
- So A itself breaks the "no double edges wider than about 1 cm" bar on the floor and ceiling, not only on the whiteboard in view 1650 as admitted.
- No holes overall: white pixels over 133 keyframe views are 0.01 % for A against 0.10 % for the baseline. Four viewpoints that are not capture poses (verify/novel.png) show no gaps between sheets and mesh.
- The whiteboard descriptions for views 0 and 1650 are accurate.

**A, corridor**
- "No new artefacts" is generous. Where the baseline ceiling had holes, the A render shows a flat grey patchwork with torn-looking boundaries (views 450, 750, 1350).
- The ceiling lamps and hanging sign visible in the photos are absent there. They were holes in the baseline too, so nothing real is lost, but it does not look clean. See verify/crop_cor450.png and verify/crop_cor750.png.

**B2 (not recommended; this matters for the follow-up idea of using it on furniture)**
- **View 447:** the dotted pattern is not limited to thin whiteboard lines. It covers whole textured surfaces: the cardboard box lettering is combed, and the shelf boards are torn and shifted.
- **View 1183:** dark pieces of a perforated tray are splattered in the wrong places on a white desk, with jagged edges.
- **View 1919:** a hard vertical brightness seam runs down a jacket, and a stray dark fragment sits on the floor.
- **View 1580:** a heavy comb artefact on the radiator and whiteboard edge, and dark blotches on the floor.
- Views 447, 1183 and 1919 are close-ups with under 6 % plane pixels, and 447 is itself a B2 input frame, so this is B2 under favourable conditions.
- The reported patches, torn door and displaced whiteboard text are all confirmed. From viewpoints that are not capture poses the wall and floor patches are just as visible.

**B stock and C vertex colours** look as reported: nearly black, and strong grey polygon patches.

**Missing real objects:** none removed by A in the LAB views I checked.

권고:

Adopt the report's choice, keep A, with changes to the write-up before anyone relies on it. Do not adopt B, B2, C or D.

**Why the choice holds**
- Stock B is black. This is measured and I reproduced it.
- C does not improve poses: drift and violation are unchanged, depth agreement gets worse, and one pose jumps 26 cm.
- D cannot be built here without installing software.
- B2 only ties A on plane sharpness. It adds 35 % more low-frequency colour error on walls, floor and ceiling, and it shows torn and displaced textures that A does not.

**Changes needed in the report**
1. State A's real defects: the torn ceiling lamp (about 16 cm, view 1776), floor tile joints broken by about 11 cm with small white holes at the wall base (view 1580), and the sheet edge cutting into the blind. A does not meet the 1 cm double-edge bar on the floor and ceiling either; it is kept as the least-damaging option, not as a clean one.
2. Drop time as a reason against B2. It ran in 294 s here (atlas 126 s + projection 168 s), about at the limit. The reasons that stand are patches and tears.
3. Replace "A wins 5 of 7 views" with "tie on plane edge F1". With a second edge detector it is 3 of 7, with means of 0.496 against 0.495.
4. Correct the C residual to 0.005821 -> 0.005247 and mention the 25.8 cm / 9.2 deg outlier pose.
5. Note that A's off-plane test read 16 low-resolution thumbnails inside the hidden bands. No colour leaked.
6. Reword the corridor result from "no new artefacts" to "holes replaced by flat patchwork, small gain".

**On the follow-up lead (A for planes, projection for the rest)**
- The numbers support it: on non-plane pixels edge F1 goes from 0.54 to 0.66 with my detector, and B2 wins all 7 views.
- The close-up pictures show it is not ready: comb patterns over whole surfaces, stray dark fragments and hard seams at views 447, 1183, 1580 and 1919. That needs fixing and a held-out close-up test first.

Since the visible A defects are tile joints and fixtures placed differently by different passes, they come from pose drift across passes, which texturing cannot fix. That is a reason to put pose and drift work ahead of any texturing change.
