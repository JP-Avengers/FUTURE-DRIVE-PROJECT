# 엔진 처리 시간 — 어디서 얼마나 쓰는지, 어떻게 줄일지 (E 측정, 2026-12-09)

촬영본: 연구실 12 분 (60 fps · 42,920 프레임 · 깊이 42,906 장 · zip 2.0 GB). 잰 곳: 이 PC (Intel Core Ultra 7 258V 8코어 · 32 GB · 내장 그래픽 Arc 140V, Windows).
서버(ThinkPad, 리눅스, GPU 없음)에서는 재지 못했다 — 디스크 · 디코딩 항목은 서버에서 다시 재야 한다 (아래 "서버에서 다른 점").
코드는 고치지 않았다 (모두 B · C 파일). 재현: `prof_input.py` `decode_test.py` `zip_test.py`.

## 1. 지금 (12/06 실행 554 s 중 어디에)

| 단계 | 시간 | 그 안에서 (cProfile) |
|---|---|---|
| **input** | **444 s** | zip 풀기 ≈ 300 s · 키프레임 꺼내기(stray.convert) ≈ 110 ~ 170 s · 메쉬(stray_mesh.build) ≈ 60 s |
| convert (glb_to_usd) | 39 s | 안 쟀음 (subprocess) |
| nav2 | 5 s | |
| **diagnose** | **68 s** | stray_revisit.measure (되돌아온 자리) ≈ 60 % · stray_quality.measure ≈ 25 % · detect.profile_glb ≈ 10 % |
| bundle · report | 3 s | |

프로파일 실행은 다른 작업과 같이 돌아 절대값이 10 ~ 30 % 부풀려졌다. 비율과 "무엇이 왜 느린가"만 믿을 것.

### input 안쪽

| 부분 | 잰 값 | 왜 |
|---|---|---|
| zip 풀기 (`stray.find_capture`) | **309 s** | 파일 85,816개를 하나씩 씀 (Windows 9.3 ms/파일). **zip 은 압축이 없는 '저장' 방식**(compress_type 0) 이라 깊이 2,000장을 **풀지 않고 메모리로 읽으면 0.16 s**. 같은 zip 을 WSL 리눅스 디스크에 풀면 6 s |
| 영상 전부 풀기 (`cap.grab` × 42,920) | **97 s** | 키프레임 1,999장을 꺼내려고 60 fps 영상 42,920장을 전부 CPU 로 디코딩 (333 fps). HEVC 는 건너뛰기(seek)가 더 느려서 전부 푸는 것 자체는 맞음 |
| 키프레임 색 꺼내기 `retrieve` + 두 번 줄이기 + jpg 쓰기 | 12 + 5 + 17 s | 디코딩 뒤에 **차례로** (겹치지 않음) |
| 깊이 · 신뢰도 png 읽기 (4,400장) | 13 s | 역시 차례로 |
| 키프레임 고르기 `select` × 15 | 6 s | 상한 2,000장에 맞추는 이분 탐색 |
| 되돌아온 자리 재기 (`choose_fix` → stray_revisit) | **28 s** | 깊이 · 신뢰도 1,500장 읽기 + 점 계산 — **한 스레드로 차례로**. diagnose 에서 **똑같이 한 번 더** 돈다 |
| 자세 보정 (floor + xy) | **25 s** | 키프레임 깊이 1,999장 다시 읽음 · WORKERS = 2 → 잠금 대기 21 s (읽기에 묶임) |
| TSDF 합치기 + 꺼내기 | 9 + 1 s | 실제 형상 계산은 이것뿐 |

### diagnose 안쪽

| 부분 | 왜 |
|---|---|
| `stray_revisit.measure` | input 의 auto 가 계산한 것(raw)과 같은 프레임 · 같은 점을 **처음부터 다시** 계산하고(깊이 1,500장 × 2 읽기), evaluate 를 raw · fixed 두 번 |
| `stray_quality.measure` 후보 고르기 | 프레임 42,920장마다 `os.path.exists` → **stat 49,000번**. `os.listdir` 한 번이면 됨 |
| `detect.profile_glb` | 절반이 import (trimesh · open3d · glb_to_usd 모듈) |

### 같은 깊이 파일을 몇 번 읽나

키프레임 깊이 · 신뢰도: convert(1) → depth_rule(일부) → revisit(1) → pose_fix(1) → diagnose revisit(1) → quality(일부) = **같은 장을 4 ~ 5 번**. 한 번 읽으면 98 KB 라 4,000장 × 2 = 800 MB 로 메모리에 다 있다.

## 2. 잰 대안

| 실험 | 결과 |
|---|---|
| 영상 디코딩: CPU 차례로 | 42,920장 + 1,999장 꺼내기 **109 s** (97 + 12) |
| 하드웨어 디코딩 (D3D11, 내장 그래픽) | **64 s** (디코딩 1,241 fps = 3.7배, 꺼내기는 10 ms/장으로 느려짐) |
| 하드웨어 + 구간 2 개를 프로세스 2 개로 | **35 s** (4 개도 35 s — 그래픽 디코더 한계) |
| CPU 구간 4 개 × 2 스레드 | 364 fps (차례로 333) — CPU 디코딩은 이미 8코어를 다 써서 나누는 이득이 없음 |
| zip 풀기 스레드 8 개 | 1.8 ms/파일 (1 개 9.3) → 85,816개면 150 s. **아예 안 푸는 것**이 답 |
| rgb.mp4 (850 MB) 하나만 풀기 | 1.7 s |

## 3. 설계 — 자원을 다 쓰고, 같은 일을 한 번만

1. **촬영본을 풀지 않는다.** `Capture` 하나로 폴더 · zip 을 같은 방법으로 읽는다 (`depth(i)` `conf(i)` `video_path`). zip 은 저장 방식이라 `ZipFile.open` 이 디스크 읽기와 같다. rgb.mp4 만 임시로 꺼낸다 (1.7 s). 쓰는 곳: stray.convert · depth_rule · stray_revisit · stray_fix · stray_quality — 모두 `src` 폴더에서 `cv2.imread` 하는 자리.
2. **깊이는 한 번 읽어 넘긴다.** `Capture` 가 읽은 장을 메모리에 들고(LRU 또는 그냥 dict, 상한 1 GB) 뒤 단계가 같은 객체를 받는다. ctx 에 실어 stages 사이를 건넌다.
3. **영상은 구간을 나눠 동시에, 색 꺼내기 · 쓰기는 디코딩과 겹쳐서.** 하드웨어 디코딩이 되면 쓰고(`CAP_PROP_HW_ACCELERATION`, 안 되면 저절로 CPU), 프로세스 2 개가 앞뒤 절반을 맡고, 꺼낸 장은 스레드 풀이 줄이고 jpg 로 쓴다. 결과(키프레임 번호 · 자세 · 깊이 규칙)는 지금과 같다 — 고르기는 자세로 하고 영상은 색만 주기 때문.
4. **되돌아온 자리는 한 번만.** input 의 `choose_fix` 가 구한 점(`fr`) · raw 평가를 ctx(또는 `input_map/stray_revisit.json` + npz)에 남기고, diagnose 는 fixed 평가만 더한다. `_points` 자체도 스레드 8 개로.
5. **자세 보정 · 품질 재기도 8 스레드.** `stray_fix.WORKERS` 2 → 코어 수. `stray_quality` 후보는 `listdir` 한 번.
6. **단계 겹치기.** nav2 와 diagnose 는 서로 안 읽는다 → 동시에. (T4 를 넣으면 메쉬가 나온 뒤 convert · diagnose 와 동시에 돈다 — `experiments/visual_quality`.)
7. **import 미리.** 엔진이 뜰 때 trimesh · open3d · glb_to_usd 를 한 번 읽어 두면 profile_glb 의 절반이 사라진다.

### 예상 (이 PC, 어림 — 만들고 재야 함)

| 단계 | 지금 | 뒤 |
|---|---|---|
| zip | 300 s | **0 ~ 2 s** |
| 키프레임 꺼내기 | 110 ~ 170 s | **35 ~ 50 s** (하드웨어) · CPU 만이면 ≈ 100 s (디코딩이 바닥) |
| 메쉬 (revisit · 보정 · TSDF) | 60 s | **25 ~ 30 s** |
| convert + nav2 | 44 s | 40 s (nav2 를 diagnose 와 겹침) |
| diagnose | 68 s | **20 ~ 25 s** |
| **합** | **554 s (9 분 14 초)** | **≈ 2 분 ~ 2 분 30 초** (하드웨어 디코딩) · **≈ 3 분 30 초** (CPU 디코딩) |

결과(메쉬 · 키프레임 · 진단 수치)는 바뀌지 않아야 한다 — `tests/run.sh` 의 "같은 입력 두 번" 과 복원 정확도로 확인.

### 서버에서 다른 점

- 리눅스 ext4 는 작은 파일 쓰기가 빨라 zip 풀기가 300 s 가 아니라 수십 s 일 것 (1 번은 그래도 이득 — 디스크 2 GB 도 안 씀).
- ThinkPad 에 GPU 가 없으면 3 번의 하드웨어 디코딩은 못 쓴다. 인텔 내장 그래픽이 있으면 VAAPI 로 될 수 있음 (`ffmpeg -hwaccels`, D 에게 확인). CPU 디코딩 속도는 서버 CPU 로 다시 재야 한다.
- 가장 확실한 다른 길: **아이폰 앱이 60 fps 대신 30 fps 로 찍거나, 키프레임만 보내기** (D 의 앱) — 디코딩이 절반 또는 0 이 된다. 깊이는 어차피 키프레임만 쓴다.

## 4. 만든 뒤 (12/10 밤 — 사용자 허락으로 B · C 파일까지 E 가 고침)

연구실 촬영(12 분 · 42,920 프레임 · zip 2.0 GB), 이 PC(코어 8 · 램 32 GB · Arc 140V), 혼자 돌렸을 때. 결과는 같은 입력 두 번 모두 메쉬 바이트 · 진단 JSON 동일, `tests/run.sh` TESTS_OK.

| 단계 | 전 | 후 | 몇 % | 어떻게 |
|---|---|---|---|---|
| zip 풀기 | ≈ 300 s | ≈ 57 s | 19 % | 스레드 8 개 (1 번 "풀지 않기" 대신 — 뒤 단계 · 서버 정리가 `_unzip/` 을 전제로 해서 그대로 둠) |
| 키프레임 꺼내기 | 110 ~ 170 s | ≈ 50 s | 30 ~ 45 % | 하드웨어 디코딩 + 디코딩 스레드와 (깊이 읽기 · 줄이기 · 인코딩) 스레드 풀을 겹침. 원래 크기 사진(`keyframes/full/`)도 이때 같이 씀 — T4 가 영상을 다시 풀지 않게 |
| 메쉬 (auto · 보정 · TSDF) | 87 s | 89 s | 100 % | 스레드 8 개로 했지만 `_points` 는 GIL 에 묶여 그대로 (프로세스 풀이면 4 s — 다음 일). BLAS 스레드를 1 로 고정(풀 스레드 × BLAS 스레드가 서로 잠금) |
| input 합 | 444 s | **197 s** | 44 % | |
| convert (USD) | 39 s | 23 s | 59 % | 무거운 모듈 미리 import (`core.preload`) |
| nav2 | 5 s | 1 s | | (같은 것 — 측정 차이) |
| diagnose | 68 s | **20 s** | 29 % | 되돌아온 자리를 input 에서 잰 것을 받아 다시 안 잼 · 깊이는 png 캐시 · quality 는 listdir 한 번 |
| **합** | **554 s (9 분 14 초)** | **244 s (4 분 4 초)** | **44 %** | |

trade-off (결과가 바뀌는 것):
- 키프레임 색이 영상 프레임 i 가 아니라 **i-1** (`S2S_COLOR_SHIFT=0` 이면 예전처럼). 사진이 깊이 · 자세보다 한 프레임 늦다는 측정(`experiments/visual_quality/one_frame`, 12/10 다시 잼: 142 장 중 i-1 이 74 장 · i 가 16 장)에 따른 것 — 메쉬 색이 깊이와 맞게 됨. 형상(depth · calib · 자세)은 바이트까지 같음.
- 긴 촬영(> 300 s)의 진단 `revisit` 수치는 auto 와 같은 프레임 간격(촬영 초 / 3000)으로 잰 값 — 0.1 s 간격으로 다시 재지 않음. 짧은 촬영은 전과 같음.
- 하드웨어 디코딩은 색이 ±1 수준 다를 수 있음 (`S2S_HWDEC=0` 으로 끄면 CPU — 예전과 같음, 1.5 배 느림).
- 램: png 캐시 상한 1.5 GB(`S2S_PNG_CACHE_MB`) + 되돌아온 자리 점 수백 MB 를 diagnose 까지 들고 있음. 32 GB PC 에서도 여유. 서버 64 GB.
- 디스크: `keyframes/full/` 0.75 GB / 2,000 장 — 서버가 끝난 작업에서 `_unzip` 과 같이 지워야 함 (D, 통합 기록 12/10).

안 한 것: 1 번(zip 을 풀지 않기 — 서버 정리 · 다른 단계가 `_unzip` 을 전제), 6 번(nav2 · diagnose 겹치기 — nav2 가 1 s 라 이득 없음), `_points` 프로세스 풀, 서버 GPU(NVDEC — `server_check.sh` 로 먼저 확인).

## 5. 누가 고치나 (원래 계획)

| 항목 | 파일 | 주인 |
|---|---|---|
| 1 · 2 · 3 · 4 · 5 | `stray.py` `stray_mesh.py` `stray_revisit.py` `stray_fix.py` `stray_quality.py` | B |
| 4 (ctx 넘기기) · 6 · 7 | `stages.py` `detect.py` `core.py` | C |

E 는 재기와 설계까지. 고치는 것은 주인에게 요청하거나, 허락을 받고 E 가 PR 로 낸다.
