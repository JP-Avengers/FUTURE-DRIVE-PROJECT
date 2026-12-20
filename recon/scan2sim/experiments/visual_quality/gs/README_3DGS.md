# 3D Gaussian Splatting 으로 다시 만들어 메쉬와 견주기

엔진이 만든 TSDF 메쉬와 같은 촬영본 · 같은 카메라 자세로 3D Gaussian Splatting(3DGS)을 학습해, 같은 시점에서 [사진 | 메쉬 | 3DGS] 를 나란히 놓고 검증 뷰 PSNR 을 잰다.
`README.md` 4절 7번("GPU 에서 Gaussian splat — 사람이 보는 용도")의 첫 시험이다. 엔진 · 서버 · 시험은 바뀌지 않는다.

- SfM(COLMAP)은 돌리지 않는다. 엔진의 자세(`s2c.load` 의 `P_fix` = 메쉬를 만든 자세)를 COLMAP 바이너리 형식으로 **내보내기만** 한다 → 3DGS 와 메쉬가 같은 좌표(맵 좌표, Z 위, m).
- 처음 가우시안 자리는 SfM 점 대신 **메쉬 정점**(색 포함)에서 고른다.
- 촬영본 · 사진 · 학습 결과 · 비교 그림은 저장소에 넣지 않는다(사람 · 실내가 찍혀 있음). 데이터셋 · 결과 폴더는 저장소 밖에 둔다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `colmap_io.py` | COLMAP 바이너리(`cameras.bin` · `images.bin` · `points3D.bin`) 쓰기 · 읽기. `python colmap_io.py` = 자가 점검 |
| `gs_export.py` | 작업 폴더 → 데이터셋(`images/` · `sparse/0/` · `gs_meta.json`) |
| `gs_compare.py` | 학습 결과 + 메쉬 + 사진 → 비교 그림 · 뷰별 PSNR/SSIM/LPIPS/또렷함 표 |
| `gs_view.py` | 브라우저 뷰어 — 메쉬와 3DGS 를 같은 시점에서 반반으로 |
| `gs_offpath.py` | 촬영 경로에서 벗어난 시점의 그림(메쉬 · 결과들 나란히) + 길쭉한 가우시안 비율 (5절) |
| `gs_depth_tracks.py` | 데이터셋의 점마다 "어느 사진에서 보이는가"를 붙인 새 데이터셋 — gsplat `--depth-loss` 용 (5절) |
| `patch_depth_loss.py` | gsplat 예제의 깊이 손실을 빈 화소에 안전하게 고침 (5절) |

`gs_export.py` · `gs_compare.py` · `gs_view.py` · `gs_offpath.py` · `gs_depth_tracks.py` 는 한 단계 위의 `s2c.py` 를 쓴다(작업 폴더 읽기 · 메쉬 그리기).

## 0. 환경 (2026-12-20, 집 데스크탑 — RTX 5060 Ti 16 GB · WSL2 Ubuntu 24.04 에서 확인)

RTX 50 시리즈(sm_120)는 CUDA 12.8 로 빌드한 PyTorch 가 필요하고, gsplat 은 그 PyTorch 에 맞춰 소스에서 빌드한다.

```bash
# (root) 컴파일러 · 헤더만 — WSL 은 Windows 드라이버를 쓰므로 드라이버 패키지는 넣지 않는다
apt-get install -y python3.12-venv python3.12-dev build-essential git unzip
wget https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb && dpkg -i cuda-keyring_1.1-1_all.deb
apt-get update && apt-get install -y cuda-compiler-12-8 cuda-libraries-dev-12-8

# (사용자) 학습용 venv
python3 -m venv ~/venvs/gs && source ~/venvs/gs/bin/activate
pip install -U pip setuptools wheel ninja
pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu128
git clone --recursive --branch v1.5.3 https://github.com/nerfstudio-project/gsplat ~/gs/gsplat
export CUDA_HOME=/usr/local/cuda-12.8 PATH=/usr/local/cuda-12.8/bin:$PATH TORCH_CUDA_ARCH_LIST="12.0"
pip install numpy==1.26.4 jaxtyping rich
pip install --no-build-isolation ~/gs/gsplat                                  # CUDA 코드 빌드 (약 5분)
sed 's/^opencv-python$/opencv-python-headless/' ~/gs/gsplat/examples/requirements.txt > /tmp/req.txt
pip install --no-build-isolation -r /tmp/req.txt                             # 예제(simple_trainer.py)가 쓰는 것 — fused-ssim 등도 여기서 빌드
pip install open3d==0.19.0 scipy trimesh usd-core==26.8                      # s2c.py 가 쓰는 것
```

- gsplat v1.5.3 예제는 `numpy<2` 를 요구하고 엔진(`recon/requirements.txt`)은 `numpy==2.5.3` 이다. 그래서 venv 를 둘로 나눈다: 엔진은 `recon/requirements.txt` 그대로 만든 venv, 내보내기 · 학습 · 비교는 위의 `~/venvs/gs`.
- pip 가 torch 를 다른 빌드로 바꾸지 않게, 뒤의 `pip install` 에는 `-c constraints.txt`(torch · torchvision · numpy 버전 고정)와 `--extra-index-url https://download.pytorch.org/whl/cu128` 을 같이 준다.
- 확인: `python -c "import torch; print(torch.cuda.get_device_name(0), torch.cuda.get_arch_list())"` 에 `sm_120` 이 보여야 한다.

## 1. 작업 폴더 만들기 (엔진 venv)

```bash
cd recon
python -m scan2sim <촬영본.zip> --out <작업>          # input_map/keyframes/full (원래 크기 키프레임) · build/mesh_raw.ply 가 생김
```

`S2S_KEEP_FULL=0` 으로 돌린 작업 폴더에는 원래 크기 키프레임이 없어 내보낼 수 없다.

## 2. 내보내기 (`~/venvs/gs`)

```bash
cd recon/scan2sim/experiments/visual_quality/gs
python gs_export.py <작업> <데이터셋> --scale 2          # 1920×1440 → 960×720 PNG, 처음 점 40만 개
```

- 사진: 엔진이 고른 영상 프레임(`keyframes/full/<id>.jpg`) 그대로. 엔진과 같은 색 · 같은 시각.
- 내부 파라미터: 아이폰이 프레임마다 적은 값(odometry.csv 의 fx · fy · cx · cy)을 사진마다 카메라 하나로 쓴다. 엔진 · OpenCV 는 화소 가운데가 (0, 0), COLMAP · gsplat 은 (0.5, 0.5) 라서 주점에 0.5 를 더한다.
- 자세: `P_fix`(카메라 광학 → 맵)의 역행렬을 사원수 + 이동으로. 쓴 파일을 다시 읽어 왕복 오차를 확인한다.
- 검증 사진: 이름 순서로 8장마다 한 장(gsplat 의 `--test-every 8` 과 같은 규칙). `gs_meta.json` 의 `split` 에 적힌다.

## 3. 학습 (`~/venvs/gs`, gsplat 예제)

```bash
cd ~/gs/gsplat/examples
# 먼저 짧게 — 2,000 걸음(1~2분). 끝에 PSNR 이 찍히고 ckpts/ 가 생기면 정상. 처음에 찍히는 "Scene scale: …" 을 적어 둔다
python simple_trainer.py default --data-dir <데이터셋> --data-factor 1 --result-dir <결과>_smoke \
    --no-normalize-world-space --disable-viewer --disable-video --test-every 8 \
    --max-steps 2000 --eval-steps 2000 --save-steps 2000
# 본 학습 — 30,000 걸음. A404 · 연구실 촬영본 둘에서 끝까지 돈 설정 (MCMC 전략)
python simple_trainer.py mcmc --data-dir <데이터셋> --data-factor 1 --result-dir <결과> \
    --no-normalize-world-space --disable-viewer --disable-video --test-every 8 \
    --max-steps 30000 --eval-steps 7000 30000 --save-steps 7000 30000 \
    --near-plane 0.2 --strategy.cap-max 1400000 --strategy.noise-lr 5e3 \
    --pose-opt --pose-opt-lr 1e-4 --visible-adam
```

- **`--no-normalize-world-space` 는 꼭 준다.** 안 주면 gsplat 이 장면을 주축에 맞춰 돌리고 크기를 바꿔, 메쉬와 같은 자리에 놓이지 않는다.
- `--data-factor 1`: 이미 줄여서 내보냈으므로 gsplat 에서는 더 줄이지 않는다.
- 옵션 이름은 이 버전(tyro)에서 `-` 로 쓴다(`--data-dir`). `python simple_trainer.py mcmc --help` 로 확인.
- **`--near-plane 0.2`**: gsplat 예제의 기본값은 0.01 m 다. 방 안을 걸어 다니며 찍은 촬영본에서는 카메라 바로 앞(1~3 cm)에 불투명한 가우시안이 쌓여 그 구간의 뷰가 통째로 가려졌다(A404 기본 설정: 학습 뷰 72장 · 검증 뷰 13장이 15 dB 아래 — 노출이 바뀌는 창가 · 어두운 복도 구간). 0.2 m 는 3DGS 원 구현이 쓰는 값이다.
- **`--strategy.noise-lr 5e3`**: MCMC 가 가우시안 자리에 넣는 노이즈는 위치 학습률(장면 크기에 비례) × 공분산(크기의 제곱)에 비례한다. 좌표를 정규화하지 않은 미터 단위 장면에서는 기본값(5e5)이 너무 커서 수렴하지 않았다(A404: 7,000 걸음에 14.8 dB). 5e3 은 방 크기 장면 둘(Scene scale 9.3 · 4.7)에서 돌려 본 값이다.
- **`--pose-opt --pose-opt-lr 1e-4`**: 학습 중 카메라 자세를 사진마다 조금씩 같이 고친다(SfM 이 아니다 — 엔진 자세에서 시작). 엔진 자세 그대로면 사진끼리 1 cm · 0.2° 쯤 서로 안 맞아 3DGS 가 메쉬보다 뿌옇게 나왔다(A404: 또렷함 0.72 대 메쉬 0.76, 학습에 쓴 사진조차 25.5 dB). 켜면 0.78. 기본 학습률(1e-5)은 미터 단위 장면에서 움직일 폭이 몇 mm 라고 어림해 1e-4 로 올렸다 — 이 값 하나만 돌려 봤다.
- **`--visible-adam`**: 화면에 보이는 가우시안만 갱신한다. 없으면 연구실(12분, 가까이 붙어 찍은 장이 많음) · 복도 촬영본에서 MCMC 가 무너졌다 — 100 걸음마다 죽어 옮겨지는 가우시안이 계속 불어(로그의 `Relocated N GSs`: A404 는 20 만에 머무는데 연구실은 6,600 걸음에 138 만 / 140 만) 화면이 한 색이 되고, 흩어진 큰 가우시안 때문에 GPU 메모리가 넘쳐 `CUDA driver error: device not ready` 로 죽는다. A404 도 켜는 쪽이 더 또렷하고(0.78 → 0.83) 빨랐다(32분 → 17분).
- 자세를 같이 고치면 장면이 엔진 자세에서 1 cm 남짓 움직인다. 그래서 엔진 자세 그대로인 검증 사진으로 잰 PSNR 은 내려가고(A404: 25.0 → 23.2), 검증 뷰마다 자세만 맞춘 뒤 재면 오른다(25.9 → 26.9) — 4절의 `--refine-pose`.
- 긴 장면(복도 왕복 45 m, Scene scale 28.6)은 `--global-scale 0.33` 을 더해 돌렸다 — gsplat 이 위치 학습률에 장면 크기를 곱하므로 방 크기 장면 수준(9 안팎)으로 줄인 것. 이 옵션 없이도 되는지는 돌려 보지 않았다.
- 기본 전략으로 돌리려면 `mcmc` 대신 `default`, `--strategy.*` 두 개는 뺀다(`--near-plane 0.2` 는 그대로).
- `--use-fused-bilagrid`(사진마다 색 보정)를 더하면 가려지는 뷰는 줄지만, 그림이 '평균 노출'로 그려져 사진과 바로 견준 PSNR 은 내려간다.
- 끝나면 `<결과>/ckpts/ckpt_29999_rank0.pt` · `<결과>/stats/val_step29999.json`(검증 PSNR · SSIM · LPIPS · 가우시안 수) · `train_step29999_rank0.json`(학습 시간 · 메모리).

## 4. 견주기 (`~/venvs/gs`)

```bash
cd recon/scan2sim/experiments/visual_quality/gs
python gs_compare.py <데이터셋> <결과> <출력>                       # 검증 뷰 전부: 뷰별 PSNR/SSIM (psnr_val.csv · metrics.json) + 작은 그림 (cmp/)
python gs_compare.py <데이터셋> <결과> <출력> --views 400,656,768   # 고른 키프레임만 원래 크기 PNG + sheet.png
python gs_compare.py <데이터셋> <결과> <출력> --refine-pose 50      # 뷰마다 카메라 자세만 50 걸음 사진에 맞춘 뒤에도 잼 (*_ref 열) — 그림도 맞춘 자세에서
python gs_view.py <데이터셋> <결과> [<결과 2> …] --port 8080         # 브라우저(http://localhost:8080)에서 메쉬 ↔ 3DGS 를 같은 시점 반반으로
```

- 세 칸 모두 같은 카메라(그 키프레임의 엔진 자세 · 내부 파라미터)다. 메쉬는 `build/mesh_raw.ply` 의 정점 색을 광선으로 그린 것(`s2c.Scene`), 면이 없는 화소는 흰색.
- 3DGS 는 학습 때와 같은 near plane 으로 그린다(`<결과>/cfg.yml` 에서 읽음, `--near` 로 바꿀 수 있음).
- PSNR 은 뷰마다 구해 평균한다(gsplat 의 검증과 같은 셈). `metrics.json` 의 `trainer_val_stats.psnr` 과 `mean.psnr_gs` 가 같아야 한다 — 다르면 자세 · 내부 파라미터 · 크기 가운데 무엇이 어긋난 것이다.
- `psnr_cc_*` 는 그림의 색을 그 사진에 선형 변환 하나(3×4)로 맞춘 뒤의 PSNR 이다. 사진마다 노출 · 화이트밸런스가 달라 생기는 차이를 빼고 보는 값으로, 메쉬 · 3DGS 에 같은 식을 쓴다.
- `lpips_*` 는 LPIPS(alex), `sharp_*` 는 또렷함 = 밝기 기울기 크기 평균 ÷ 사진의 것(1 = 사진만큼). PSNR 이 높아도 뿌연 결과를 가려내려고 넣었다.
- `--refine-pose N` 은 가우시안을 그대로 두고 그 뷰의 카메라 자세만 N 걸음(한 걸음에 많아야 1 mm · 0.017°) 사진에 맞춘 뒤 다시 잰다. 3DGS 로 맞춘 자세를 메쉬에도 쓴다(메쉬 값은 거의 안 변함). 엔진 자세 그대로의 값보다 3DGS 에 유리한 값이니 둘 다 적을 것.
- 검증 뷰 가운데 15 dB 아래가 여럿이면 그 그림(`cmp/`)부터 볼 것 — 화면이 한 색으로 덮였으면 카메라 앞 가우시안 문제이거나(3절 near plane) MCMC 가 무너진 것이다(3절 `--visible-adam`).
- `gs_view.py`: 왼쪽 · 오른쪽에 메쉬 또는 학습 결과를 골라 반반으로 본다. 학습과 GPU 를 같이 쓰므로, 학습이 무너져 GPU 장치가 죽으면 뷰어도 죽는다.
- 그림 라벨은 영문이다(OpenCV 는 한글을 못 찍음).

## 5. 촬영 경로에서 벗어난 시점 · 깊이 손실 (12/21, A404)

검증 사진은 촬영 경로 위의 장이라 4절의 수치는 경로에서 벗어난 시점을 말해 주지 않는다. 뷰어에서 시점을 옮기면 3DGS 에 줄무늬 · 바늘 모양이 보인다.

```bash
python gs_offpath.py <데이터셋> <출력 앞머리> final=<결과> [depth0.1=<결과 2> …] --kfs 648,1056   # 경로 위 · 밖 네 시점을 메쉬와 나란히 + 길쭉한 가우시안 비율
python gs_depth_tracks.py <데이터셋> <새 데이터셋>                  # 점마다 "어느 사진에서 보이는가"를 붙임 (깊이 손실용)
python patch_depth_loss.py ~/gs/gsplat/examples/simple_trainer.py    # gsplat 의 깊이 손실을 빈 화소에 안전하게 (한 번만)
# 학습: 3절 명령에서 --data-dir 를 새 데이터셋으로 바꾸고 끝에 --depth-loss --depth-lambda 0.1
```

- **경로 밖에서는 3DGS 가 흐트러진다.** A404 의 두 자리(키프레임 648 · 1056)에서 카메라를 0.6 ~ 0.8 m 옮기거나 25 ~ 40° 돌려 그리면 줄무늬가 생기고 벽 · 책상 옆면이 번진다. 같은 시점에서 메쉬는 뭉개지고 구멍이 있어도 모양이 흐트러지지 않는다. 견줄 사진이 없는 시점이라 수치는 없다 — 눈으로 본 것.
- 길쭉한 가우시안(불투명도 0.05 넘는 것 가운데 긴 축이 가운데 축의 10배 넘는 것)의 비율: A404 2.0 % · 연구실 0.3 % · 복도 10.0 %. `--visible-adam` 이 없던 A404 의 앞선 두 실행은 14.7 % · 16.4 % 였다.
- 학습이 끝난 뒤에 긴 축을 가운데 축의 8배 · 3배로 잘라도 경로 밖 그림은 눈에 띄게 달라지지 않았다(3배로 자르면 경로 위에서 책상 다리가 끊긴다). 긴 것 몇 개의 문제가 아니다.
- **깊이 손실을 넣어도 풀리지 않았다.** 그때까지 LiDAR 로 얻은 형상은 처음 점 자리에만 쓰였다 — gsplat 의 `--depth-loss` 는 점마다 보이는 사진 목록(SfM 의 track)이 있어야 하는데 `gs_export.py` 는 그것을 쓰지 않는다. `gs_depth_tracks.py` 로 같은 점 40만 · 같은 자세에 그 목록만 붙여(메쉬에 가려지는 점은 광선으로 뺌, 사진마다 최대 6,000점, 모두 7,129,101 쌍) 3절의 설정에 `--depth-loss` 만 더해 한 번씩 학습했다. 깊이 정답은 LiDAR 깊이 사진 원본이 아니라 **TSDF 메쉬 표면의 깊이**다.

  | A404 검증 152장 | PSNR (dB) | 자세 맞춘 뒤 | SSIM | LPIPS | 또렷함 | 길쭉한 것 | 학습 |
  |---|---|---|---|---|---|---|---|
  | 깊이 없음 (3절 그대로) | 23.22 | 26.90 | 0.837 | 0.220 | 0.83 | 2.0 % | 16분 57초 |
  | `--depth-lambda 0.1` | 22.81 | 25.69 | 0.836 | 0.228 | 0.85 | 1.7 % | 18분 46초 |
  | `--depth-lambda 0.5` | 22.65 | 24.08 | 0.841 | 0.262 | 0.81 | 1.1 % | 18분 23초 |

  경로 밖의 줄무늬 · 번짐은 그대로였다(한 자리에서 0.5 일 때 흰 벽이 조금 깨끗해진 정도). 그리고 **메쉬에 모양이 없는 것이 지워졌다** — 흰 의자의 등받이 · 팔걸이가 경로 위에서도 0.1 에서 뭉개지고 0.5 에서 거의 사라지며, 책상 다리 하나가 0.5 에서 없어진다. 메쉬가 틀린 곳을 정답으로 가르친 셈이다. 한 번도 안 찍힌 면(책상 밑면)은 깊이가 있어도 지저분하다.
- gsplat 의 깊이 손실은 가우시안이 하나도 안 그려진 빈 화소에서 0 으로 나눈다. 고치지 않으면 A404 에서 70 걸음 만에 loss 가 NaN 이 되고 500 걸음의 가우시안 옮기기에서 죽는다. `patch_depth_loss.py` 가 빈 화소에 닿은 표본을 빼도록 고친다(v1.5.3 에서 확인, `--depth-loss` 를 안 쓰는 학습에는 영향 없음).
- 해 보지 않은 것: LiDAR 깊이 사진 원본(256×192)을 정답으로 쓰기 · 2DGS · 다른 높이 · 방향에서 더 찍기. 깊이 가중은 두 값을 한 번씩만 돌렸다. 경로 밖이 흐트러지는 까닭(한 번 걸으며 손 높이에서만 찍어 면마다 좁은 각도에서만 봄)은 그림을 보고 한 짐작이고 따로 가르지 않았다.

## 알아 둘 것

- 3DGS 의 좌표 = 맵 좌표다. Isaac Sim 씬 좌표로 옮기려면 `build/transform.json` 의 `T_input_to_scene` 을 곱한다(메쉬와 같음).
- 사진은 움직이며 찍은 영상의 프레임이라 흔들림(모션 블러)이 있고, 자세에는 긴 구간의 어긋남이 남아 있다(`README.md` 2절). `--pose-opt` 가 사진마다 1 cm 안팎을 고쳐 주지만 그보다 큰 어긋남은 그대로다 — 연구실 촬영본은 방을 넓게 본 뷰가 흐리다.
- 엔진이 저장한 키프레임 사진(`keyframes/full`)은 영상의 r−1 프레임이고(r = 그 시각에 가장 가까운 odometry 줄), 깊이와 가장 잘 맞는 프레임도 r−1 이었다(A404 · 연구실, `one_frame/shift_test.py`). 지금 엔진에서는 사진과 자세의 시각이 맞는다.
- 아이폰은 촬영 중 노출을 스스로 바꾼다(A404: 메쉬 색에 견준 밝기가 프레임의 90 % 에서 0.70 ~ 1.24 배, 심한 구간은 0.5 ~ 1.5 배). 밝기가 크게 바뀌는 구간 · 제자리에서 빠르게 도는 구간이 3DGS 가 가장 약한 곳이다.
- 검증 사진은 학습 사진 사이사이의 장이다(8장마다 한 장). 학습 사진에서 멀리 떨어진 시점의 품질을 말해 주지는 않는다 — 그런 시점에서는 흐트러진다(5절).
