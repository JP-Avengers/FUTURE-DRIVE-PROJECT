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

아직 검증 전.
