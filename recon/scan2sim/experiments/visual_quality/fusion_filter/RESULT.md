# 여러 장이 본 면만 메쉬로 — 결과

엔진에 연결 안 됨. 시험 자료(촬영본 · 그림 · 메쉬)는 저장소에 없음. 아래 `<SCRATCH>` `<REPO>` `<PYTHON>` 은 작업한 PC 의 경로를 지운 자리표.

**상태(만든 쪽 보고): partial**

아래는 에이전트 보고 원문(영어)이다.

## 무엇을 만들었나

Result: recommend NOT adopting a VoxelBlockGrid weight threshold. I built fuse.py, a CPU VoxelBlockGrid fusion that uses the engine's 2 cm voxel, 8 cm truncation and 5 m depth_max, writes a vertex-coloured mesh_w<thr>.ply in the map frame, and accepts any pose array P. One integration pass can be extracted at several thresholds.

What I found on the LAB capture (P_fix):
- The weight threshold does not reduce violation_rate in any useful way. The engine mesh is 1.12 %. My w0 mesh is 1.83 %, so even w0 is worse than the engine. w2 gives 1.61 %, w3 1.66 %, w5 1.67 % and w8 1.85 %. The seen-through vertices are well-observed surfaces (floor and grazing surfaces, drifted double layers), not weakly-observed debris.
- Small pieces fall from 2622 (w0) to 1789 (w3) and 1231 (w8). That is still 1.2k to 1.8k pieces, and I did not use the weight threshold to remove them.
- Pictures at 79, 1446, 1032 and 1776 show that w3 and w8 open white holes in real surfaces: floor under chairs, shelf backs, the mirror and ceiling. The melted furniture blobs are not removed. Chair legs, the table leg and the shelf-edge rims are not removed at w3 (they are only thin in the underlying data), but holes are already visible at w3, and w8 clearly eats shelf and mirror surface.
- The ARKit confidence gating I tried is worse. Confidence 2 only (w0): violation 2.97 %. Confidence 2 within 3 m (w0): 4.95 %.
- Corridor regression (single pass): violation is about 0 for all meshes (engine 0.02 %, w0 0.21 %, w3 0.03 %, w5 0.02 %). w3 removes 18 % of triangles and small pieces drop from 10370 to 5950, but the pictures show more white holes along wall edges and the ceiling.
- A trivial post-filter beats every weight setting: delete connected pieces under 200 triangles from the engine mesh. Violation goes 1.12 to 0.98 %, small pieces 3075 to 0, small area 1.12 to 0 %, and only 2.2 % of triangles are lost. No holes were checked in pictures for this variant, so check it visually before adopting.
- Time: the tensor path takes about 20 to 22 s for 1999 frames, including two extractions and writing the .ply files. The engine's recorded unloaded figure is 19.6 s, so about 1.1x. Back-to-back on the loaded laptop, the engine build took 218 s and 83 s against 22 s and 20 s for the tensor path. Load makes the absolute numbers unreliable, but the tensor path is not slower. The 2x time criterion is met.

The fair-comparison check passes only for geometry. Surface-to-surface distance between the engine mesh and my w0 mesh was 5.0 mm median at first. A half-pixel convention difference (Open3D's tensor API versus the legacy volume) caused part of it. Adding +0.5 px to cx and cy (pix_off, the default) brought it to 2.1 mm median on the every-8th-frame subset. Pictures of engine and w0 are visually the same. The violation rate still does not match: 2.69 % versus 2.09 % on the subset, and 1.83 % versus 1.12 % on the full capture. I did not find the cause. I ruled out truncation width and the pixel offset. Possible causes are a different truncation distance metric or different marching-cubes interpolation. I judged thresholds relative to my own w0 and also against the engine.

Verdict on the PASS criterion: not met. No setting lowers violation_rate clearly, and every threshold of 3 or above visibly removes real surface. The weight threshold only helps small-piece count, and the small-piece post-filter does that better at no cost.

## 잰 숫자

LAB, P_fix, measured with measure.py (violation_rate every 10th keyframe, 200k vertices; components; surface distance):
engine mesh_raw.ply: violated 1.12 %, pieces 3165, small pieces 3075, small area 1.12 %, triangles 1,887,389
VBG w0 (pix_off 0.5): violated 1.83 %, pieces 2723, small pieces 2622, small area 1.04 %, triangles 1,850,475
VBG w2: 1.61 %, 1940 pieces, 1892 small, small area 0.67 %, 1,593,844 triangles
VBG w3: 1.66 %, 1830 pieces, 1789 small, small area 0.70 %, 1,515,894 triangles
VBG w5: 1.67 %, 1413 pieces, 1384 small, small area 0.56 %, 1,404,383 triangles
VBG w8: 1.85 %, 1265 pieces, 1231 small, small area 0.47 %, 1,284,692 triangles
VBG w0 without the half-pixel offset: 1.85 %, 2955 pieces, 2848 small
Confidence 2 only: w0 2.97 % (2178 small), w3 2.96 % (1644 small). Confidence 2 within 3 m: w0 4.95 % (1022 small), w3 4.76 % (755 small).
Engine mesh minus pieces under 200 triangles: violated 0.98 %, small pieces 0, small area 0 %, 1,845,991 triangles
Geometry match, every-8th-frame subset, engine volume versus VBG w0 (8 mm per axis aside): median surface distance 4.97 mm without the offset, 2.1 mm with +0.5 px. Violation 2.09 % versus 2.73 % (2.69 % with the offset).
Truncation test on the subset, VBG w0: trunc multiplier 2 gives 1.94 %, 3 gives 2.36 %, 4 gives 2.75 %, 6 gives 3.69 %. A narrower truncation lowers violation but departs from the engine setting.
Corridor (engine / w0 / w3 / w5): violated 0.02 / 0.21 / 0.03 / 0.02 %; small pieces 12304 / 10370 / 5950 / 4861; small area 1.20 / 1.06 / 0.65 / 0.51 %; triangles 5,936,707 / 5,769,758 / 4,715,362 / 4,414,035.
Time, full LAB capture: VBG integrate 14 to 19 s, total 20 to 22 s including two extractions and ply writes (22.4 s in the sweep run). Engine recorded 19.6 s (tsdf_meta.json). Back-to-back under load: engine 217.8 s then 82.9 s, VBG 22.1 s then 20.2 s (timing.json).
Commands: run fuse.py, then measure.py, then pics.py as shown in how_to_run.

## 돌리는 법

PY="<PYTHON>"
cd <SCRATCH>/vt2/fusion_filter
Fuse and extract several thresholds in one pass (about 25 s on LAB): PYTHONUTF8=1 "$PY" fuse.py --job lab --step 1 --out full_off --thr 0,2,3,5,8   (options: --job corridor, --conf c2 or c2_3m, --off 0.5, --depth_max 5.0)
Measure against the engine mesh: PYTHONUTF8=1 "$PY" measure.py lab m_out.json full_off/mesh_w0.ply full_off/mesh_w3.ply ...
Pictures: PYTHONUTF8=1 "$PY" pics.py lab pic.png 79,1446,1032,1776 engine=<engine mesh_raw.ply> w3=full_off/mesh_w3.ply
Use from code with other poses: import fuse; fuse.fuse(d, P_any, out_dir, thresholds=[3], pix_off=(0.5, 0.5))
Small-piece post-filter: PYTHONUTF8=1 "$PY" postfilter.py in.ply out.ply 200
Timing: PYTHONUTF8=1 "$PY" timing.py

## 알려진 문제

- The tensor w0 mesh does not reproduce the engine's violation_rate (1.83 % versus 1.12 %). I did not find the cause, so thresholds are judged mainly against my own w0. Geometry matches closely: 2.1 mm median surface distance on the subset with the +0.5 px offset.
- The shared violation metric uses np.round pixel indexing like the legacy volume. It is very sensitive to millimetre-level surface shifts near grazing floor views, so the engine-versus-tensor gap may partly be a measurement sensitivity.
- Fusion timing was taken on a heavily loaded shared laptop. The engine build ranged from 83 s to 218 s against a recorded 19.6 s unloaded. Only the order of magnitude is trustworthy, and I never re-ran the engine unloaded.
- I looked at 4 LAB viewpoints with engine, w0, w3 and w8 (79, 1032, 1446, 1776) and 3 corridor viewpoints with engine, w0, w3 and w5. Viewpoint 1650 (blinds) and viewpoint 0 and 1278 were not rendered. I did not render the engine-minus-small-pieces mesh, so a hole check on that post-filter is still open.
- The 16 cm sensor-noise style thin structures (chair legs, monitor stands) are already smeared in the 2 cm engine mesh, so I could not show them vanishing as the threshold rises. The visible damage is holes in surfaces.
- weight_threshold only takes whole-voxel counts of valid depth pixels; I did not try a threshold scaled by distance or a view-direction-diversity gate, which might separate debris from real surface better.
- pic files are large (4000 px wide); the Read tool downsamples them, so fine detail at the pixel level was not inspected.

## 따로 검증한 결과

**확인됨: False**

다시 잰 것:

Everything below is in verify/ under the fusion_filter folder (v1.py, v2.py, v3.py, p1.png). The poses are P_fix: there is no poses.npy, and this experiment only changes the fusion.

Poses are sane:
- All 1999 are rigid (det 1.0, orthonormality error 2e-15).
- Consecutive-frame step has a median of 9.1 cm, p99 11.5 cm and max 25 cm, with no jumps over 0.3 m.
- Camera heights run from -0.39 to 6.08 in the map y axis, which is plausible for the map frame.

Violation rate on LAB, default seed / seed 1 / every=5:
- Engine mesh: 1.12 / 1.12 / 3.82. The baseline reproduces exactly: pieces 3165, small pieces 3075, small area 1.12 %, triangles 1,887,389.
- w0: 1.83 / 1.82 / 5.30.
- w3: 1.66 / 1.66 / 5.53.
- w8: 1.85 / 1.86 / 6.21.
- Engine minus pieces under 200 triangles: 0.98 / 0.99 / 3.72, with 0 small pieces and 1,845,991 triangles.

All of these match the report. The ordering is stable across seeds. With denser sampling (every=5), w3 and w8 are worse than w0, so no weight threshold lowers the violation rate.

A fresh engine rebuild with build_mesh gives 1.12 % and the same piece counts as the saved mesh. A fresh w3 fuse gives the same 1830 pieces and 1,515,894 triangles but 1.61 % violation instead of 1.66 %. That is about 0.05 of sampling noise, probably because the vertex order is not deterministic.

Timing does not reproduce. On the loaded laptop I ran build_mesh and the fuse.py w3 fusion back to back, in both orders:
- Tensor first: tensor 46.9 s (integrate 43 s), engine 30.3 s, so 1.5x.
- Engine first: engine 19.1 s, tensor 57.4 s (integrate 55 s), so about 3x.

The report claims 14 to 19 s of integration, and that the tensor path is not slower than the engine. That is not supported. Under load the tensor path was 1.5x to 3x the engine, so the roughly 2x time criterion is not reliably met either. The load is noisy, but the claim cannot be confirmed.

새로 망가진 것:

Pictures: p1.png at viewpoints 0, 1650 and 1183, which the report did not show. The columns are photo, engine, w0, w3 and the engine mesh minus small pieces.
- w3 opens white holes in real surface. At 0 and 1650 there are white slits and patches along the top of the ceiling and the upper left of the frame, and the ceiling light strip edge breaks up. At 1183 a large white tear opens along the right wall and corner. Neither the engine nor w0 has these. This matches the report's "holes at w3", and its claim of ceiling and wall-edge holes on the corridor.
- w0 has a small white floating blob on the ceiling at 1650 that the engine does not. That is consistent with w0 being worse than the engine.
- The melted furniture (chair, jacket, table underside) is unchanged across all columns. Nothing real is removed beyond the holes above.
- The engine minus small pieces looks the same as the engine, with no new holes at the three views. It also drops the engine's small floating specks, such as the ceiling bits at 0. The report said this variant was not checked visually, and my check is that it is clean at views 0, 1650 and 1183. I did not look at 79, 1032, 1446 or 1776 for it, nor at the corridor.

No new undisclosed damage found.

권고:

Drop the weight threshold; the report's recommendation not to adopt it stands. I set confirmed=false only because the timing claim ("not slower", about 20 s) did not reproduce. The violation and piece-count numbers and the hole pictures all do.

No threshold lowers the violation rate: w0 is already worse than the engine (1.83 % against 1.12 %), and w3 and w8 are not better at higher sampling. The thresholds only cut small pieces, and they open visible holes in the ceiling and walls. The tensor path is also slower than the engine under load.

Adopt with changes instead: the small-piece post-filter on the engine mesh, deleting pieces under 200 triangles, using postfilter.py. It gives violation 0.98 % against 1.12 %, 0 small pieces, 0 % small area and only 2.2 % fewer triangles. It adds no holes at the three views I checked, and the engine stays the fusion path. Before adopting it, run the check on the remaining LAB viewpoints (79, 1032, 1446, 1776) and on the corridor.

Caveat: the post-filter only removes disconnected debris. It does not fix drift, doubled surfaces or the melted furniture.
