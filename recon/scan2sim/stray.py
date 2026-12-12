"""아이폰 LiDAR 원본(Stray Scanner 형식) → 맵 폴더 형식. 맵 폴더 경로(pipeline/build_usd.py)에 그대로 넣기 위한 형식 변환.

    cd recon
    python -m scan2sim.stray <촬영 폴더 또는 zip> --out <맵 폴더>

입력 (촬영 한 번 = 폴더 하나)
    rgb.mp4            색 영상 (1920×1440)
    depth/<n>.png      깊이, 16비트 mm (256×192)
    confidence/<n>.png 깊이 신뢰도 0 · 1 · 2
    odometry.csv       timestamp, frame, x, y, z, qx, qy, qz, qw, fx, fy, cx, cy — 프레임마다 자세
    camera_matrix.csv  3×3 (색 영상 크기 기준)
    짝짓기: 깊이 · 신뢰도 파일은 odometry.csv 의 frame 번호(<n>)로, 영상은 줄 순서로 (frame_ids — frame 열이 0 이상 정수로 차례대로 커지지
    않으면 깊이도 줄 순서). 자세 줄이 빠진 촬영(frame 번호가 건너뜀)에서 줄 순서로 짝지으면 그 뒤 깊이가 모두 밀림

출력 (io_rgbd.load_rtabmap_keyframes 가 읽는 모양)
    keyframes/rgb/<id>.jpg · depth/<id>.png (mm, 색에 맞춘 크기) · calib/<id>.yaml
    trajectory_camera_optical.txt   `시각 tx ty tz qx qy qz qw id` — 카메라 광학 좌표계 → 세계 (Z 가 위)
    stray_meta.json                 무엇을 얼마나 골랐는지 (깊이 규칙은 depth_rule) — 맨 끝에 씀 (= 변환을 마친 표시, scan2sim --resume 이 봄)
    시작할 때 예전 stray_meta.json · trajectory · 자세 보정 파일(pose_fix.json · floor_fix.json) · stray_quality.json 을 지움 — 중간에 멈춘
    변환이 끝난 것처럼 보이지 않게. trajectory · stray_meta.json 은 임시 이름으로 쓰고 바꿔 놓음

깊이 고르기 (conf_rule, 기본 "hf" — 11/24 기준 촬영본에서 잰 것)
    신뢰도 2 는 max_depth_m(5 m)까지 씀. 신뢰도 1 은 near_conf1_m(3 m) 안이고 세계 높이가 바닥 + floor_margin_m(10 cm) 보다 높을 때만 씀.
    신뢰도 0 은 버림. 멀리 · 비스듬히 본 바닥의 신뢰도 1 깊이가 바닥을 두 겹으로 만들었음 (1.5 m 넘는 곳부터). 기준 촬영본(키프레임 1133장)에서
    예전 규칙 · 3 m 대비: 바닥 7~20 cm 아래 겹 9.3 → 0.8 m² · 보이는 바닥 두 높이 15.8 → 3.2% · 천장 덮음 28 → 56% · 보이는 바닥 없음 0.8 → 6.9%.
    신뢰도 2 만 쓰면 어두운 물체 약 19 m² 를 잃어서 바닥보다 높은 신뢰도 1 은 남김 (Nav2 장애물 40.5 → 41.1 m²).
    바닥 높이는 먼저 한 번 훑어 정함 (floor_search): 고른 키프레임 10장마다 1장의 신뢰도 2 화소 중 위를 향한 면(세계 법선 z > 0.9 —
    stray_fix 높이 보정과 같은 법선)이고 카메라 높이 중앙값보다 0.6~2.2 m 아래인 것의 세계 높이 → 2 cm 칸 분포에서 가장 많은 칸의 30% 이상인
    가장 낮은 칸 → 그 위 10 cm 안의 봉우리 (pipeline/glb_to_usd.find_floor 와 같은 생각. 칸 경계는 예전처럼 신뢰도 2 화소의 가장 낮은 높이부터).
    11/24 밤까지는 띠 · 방향 없이 모든 신뢰도 2 화소로 훑어 천장 · 벽 · 가구 옆면이 섞였음 — 17 초 촬영본(9a5813208f)에서 카메라 0.30 m 아래
    (가구 · 벽 높이)를 바닥으로 잡았고 30 cm 관문 덕에 dist 로 빠졌음. 띠 · 위를 향한 면으로 찾으면 그 촬영본은 카메라 1.18 m 아래 (띠 안의
    위를 향한 신뢰도 2 화소의 99% 가 그 바닥 ±5 cm), 기준 촬영본은 바닥 높이 −1.547 m · 키프레임 깊이가 화소까지 예전과 같음.
    바닥을 못 찾으면 (띠 안에 위를 향한 신뢰도 2 면이 없음 · 바닥 ±5 cm 신뢰도 2 화소가 5000개 미만 · 띠 안 위를 향한 신뢰도 2 면 중
    바닥 몫이 30% 미만 · 카메라보다 0.6 m 넘게 낮지 않음) 높이 조건 없이 "dist" (신뢰도 1 은 3 m 안 · 그 밖은 2 만)로 쓰고 주의를 남김.
    몫은 띠 안 위를 향한 면 기준 — 예전처럼 모든 신뢰도 2 화소 기준(3%)이면 17 초 촬영본(바닥 2.3%, 거의 앞만 보고 찍음)이 dist 로 가는데,
    hf 가 모든 지표에서 나았음 (11/25, stray_mesh 기본 · 엔진은 그 메쉬로: 메쉬 바닥 두 겹 칸 5.2 → 0.8% · 바닥 겹침 결함 3 → 0 ·
    floor_double 21 → 0 · 보이는 바닥 없음 94.1 → 90.7% · 안 쓴 프레임 중앙 1.18 → 1.15 cm). 키프레임마다 그 장의 바닥으로 높이 조건을 거는 것은
    기준 촬영본에서 이득이 없어 (바닥 두 높이 2.7 → 2.8% · 보이는 바닥 없음 6.2 → 6.9% · 안 쓴 프레임 같음 — 바뀐 화소 0.3%) 전역 바닥 하나로 둠.
    신뢰도 그림이 없으면 3 m 안의 깊이를 모두 씀. conf_rule="min" = 예전 규칙 (신뢰도 min_conf 이상 · max_depth_m 까지).
    쓴 규칙 · 값 · 바닥 높이는 stray_meta.json 의 depth_rule — stray_quality 가 안 쓴 프레임에 같은 규칙을 씀 (depth_keep)

좌표: odometry.csv 의 자세는 카메라 광학 좌표계(x 오른쪽 · y 아래 · z 앞) → 세계이고 세계는 y 가 위 (샘플에서 프레임 사이 깊이를 겹쳐 확인,
어긋남 중앙값 1~2.5 cm). 그래서 카메라 쪽은 그대로 두고 세계만 y 위 → z 위로 돌림.
"""
import argparse
import collections
import json
import os
import queue
import shutil
import sys
import threading
import zipfile
import zlib
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from . import png_cache                                         # 깊이 · 신뢰도 png 는 한 번만 읽어 뒤 단계(revisit · 보정 · 진단)와 나눠 씀

Y_UP_TO_Z_UP = np.array([[1.0, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])   # (x, y, z) → (x, −z, y)

CALIB = """%YAML:1.0
---
camera_name: "{id}"
image_width: {w}
image_height: {h}
camera_matrix:
   rows: 3
   cols: 3
   data: [ {fx:.6f}, 0., {cx:.6f}, 0., {fy:.6f}, {cy:.6f}, 0., 0., 1. ]
distortion_coefficients:
   rows: 1
   cols: 5
   data: [ 0., 0., 0., 0., 0. ]
distortion_model: plumb_bob
"""


NEED = ("rgb.mp4", "odometry.csv", "camera_matrix.csv", "depth")
ZIP_HINT = "Stray Scanner 의 촬영 폴더 하나(rgb.mp4 · odometry.csv · camera_matrix.csv · depth/ · confidence/)를 통째로 zip 으로 묶어 올릴 것"
MIN_ROWS, MIN_S = 100, 2.0                                      # 이보다 짧은 촬영은 맵이 안 됨
COUNT_TOL, VIDEO_MIN = 2, 0.9                                   # 깊이 · 영상 장 수가 자세 줄 수와 다를 때: 2장까지는 주의, 영상은 90 % 밑이면 실패
MISS_FRAC, MISS_RUN = 0.01, 30                                  # 자세 줄의 깊이 · 신뢰도 파일이 없을 때: 전체의 1 %(적어도 COUNT_TOL 장) · 이어서 30장(60장/초에서 0.5 초)까지는 주의.
                                                                #   변환은 그 장을 빼고 넘어감. 12/6 실측: 17 Pro Max 촬영 16개 중 2개가 0.03 %(흩어진 1~2장) — 42,920장 중 14장 빠진
                                                                #   촬영에서 키프레임 2,000장 중 1장만 걸림, 무작위 1 % 면 키프레임 사이 최대 21 cm · 이어서 0.5 초면 최악 60 cm(1 초면 1.1 m)
QUAT_TOL = 0.01                                                 # 자세 사원수 길이가 1 에서 벗어나도 되는 정도
MAX_KEYFRAMES = 2000                                            # 긴 촬영은 간격을 넓혀 이 수 안으로 — 맵 빌드 시간이 키프레임 수 × (바닥 + 벽 수)에 비례 (11/23 시간 측정)
ZIP_MAX_FILES, ZIP_MAX_BYTES = 100_000, 6 * 1024 ** 3           # zip 폭탄 막기 (샘플 17 초 = 1682개 · 50 MB)
CONF_RULES = ("hf", "min")                                      # 깊이 고르기 규칙 (머리말 "깊이 고르기")
FLOOR_EVERY, FLOOR_MIN_FRAMES = 10, 30                          # 바닥 높이 훑기: 고른 키프레임 10장마다 1장 (짧은 촬영은 30장이 되게 촘촘히)
FLOOR_BIN_M, FLOOR_PEAK_FRAC, FLOOR_BAND_M = 0.02, 0.3, 0.05    # 높이 칸 · 바닥 칸 문턱(가장 많은 칸 대비) · 바닥 화소로 셀 폭(±)
FLOOR_SEARCH_M, FLOOR_UP_NZ = (0.6, 2.2), 0.9                   # 바닥을 찾는 띠 (카메라 높이 중앙값보다 이만큼 아래) · 위를 향한 면 (세계 법선 z 이상)
FLOOR_MIN_PX, FLOOR_MIN_SHARE, FLOOR_BELOW_CAM_M = 5000, 0.3, 0.6    # 바닥 ±5 cm 신뢰도 2 화소 수 · 띠 안 위를 향한 신뢰도 2 면 중 바닥 몫 · 카메라 아래 거리
                                                                     # — 이보다 적거나 낮지 않으면 바닥을 못 찾은 것 → dist 규칙
FLOOR_ALONG_PARTS, FLOOR_ALONG_NEAR_M, FLOOR_ALONG_MIN_PX, FLOOR_DRIFT_M = 10, 0.4, 500, 0.15   # 촬영 순서대로 나눈 구간 수 · 구간 바닥으로 셀 폭(찾은 바닥 ±) · 구간 최소 화소 ·
                                                                     # 구간 사이 바닥 높이가 이만큼 넘게 다르면 "바닥 몫이 적은" 까닭을 책상 · 단이 아니라 높이 틀어짐 · 경사로 알림
                                                                     # (12/2 촬영본 여덟 건: 그렇게 찍힌 세 건 28 · 28 · 38 cm, 나머지 다섯 건 3.5 ~ 9.7 cm — 잠정값)
WORKERS = os.cpu_count() or 4                                   # 키프레임마다 하는 일(깊이 고르기 · 줄이기 · jpg/png 인코딩)을 디코딩과 겹쳐 돌릴 스레드 수
DECODE_QUEUE = 3 * WORKERS                                      # 디코딩 스레드가 앞서 꺼내 둘 수 있는 장 수 (1920×1440 한 장 8.3 MB → 24장 ≈ 200 MB)
DECODE_CHUNKS = int(os.environ.get("S2S_DECODE_CHUNKS", "1"))      # 영상을 앞뒤 구간으로 나눠 디코더 여럿이 동시에 읽는 수 — 기본 1 (차례로): 색 꺼내기만 1.8 배 빨라지나 엔진에서는 메쉬 만들기(더 긴 쪽)에 가려 이득이 없음 (experiments/engine_speed 7 장). 켜면 자리는 mp4 의 프레임 시각표로 잡음 (_decode_range)
DECODE_MIN_FRAMES = int(os.environ.get("S2S_DECODE_MIN_FRAMES", "1500"))   # 이보다 짧은 영상은 나누지 않음 (구간마다 디코더를 여는 값이 이득보다 큼)
COLOR_THREADS = int(os.environ.get("S2S_COLOR_THREADS", WORKERS))   # 색 단계(프로세스)의 인코딩 스레드 수 — 메쉬 단계와 겹칠 때 코어를 나누려고 줄일 수 있음
FULL_QUALITY = 95                                               # 원래 크기 키프레임(keyframes/full) jpg 품질 — 텍스처용, 영상을 다시 풀지 않게 (S2S_KEEP_FULL=0 이면 안 씀)
UNZIP_THREADS = int(os.environ.get("S2S_UNZIP_THREADS", "8" if os.name == "nt" else "1"))                   # zip 풀기 — 저장 방식(압축 없음)이라 디스크 쓰기가 바닥. Windows 에서 1 → 8 스레드로 9.3 → 1.8 ms/파일, 리눅스 서버는 반대로 1 개가 가장 빠름 (0.8 · 8 개 3.1 s — engine_speed/README.md 4-4)


STALE =("stray_meta.json", "trajectory_camera_optical.txt", "pose_fix.json", "floor_fix.json", "stray_quality.json", "stray_revisit.json")   # convert 가 시작할 때 지우는 예전 결과


class CaptureError(Exception):
    """촬영 자료가 잘못됨 — 사용자에게 보일 문구. SystemExit 가 아니라서 scan2sim 의 core.run 이 단계 실패로 받아 보고서에 남김"""


def _write_text(path, text):
    """임시 이름으로 쓰고 바꿔 놓음 — 중간에 멈춰도 덜 쓴 파일이 남지 않게"""
    tmp = path + ".writing"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(text)
    os.replace(tmp, path)


def is_stray(path):
    return os.path.isdir(path) and all(os.path.exists(os.path.join(path, f)) for f in NEED)


def _looks_stray(path):
    """필수 4개 중 2개 이상 있으면 촬영 폴더로 봄 — 빠진 것은 convert 의 validate 가 무엇인지 알려 줌"""
    return os.path.isdir(path) and sum(os.path.exists(os.path.join(path, f)) for f in NEED) >= 2


def _zip_parts(name):
    """zip 안 이름 → 경로 조각. \\ 도 / 로 봄 (윈도우 PowerShell 5 의 Compress-Archive 등이 \\ 로 씀) · 빈 조각과 '.' 은 뺌 ('./rgb.mp4' = 'rgb.mp4')"""
    return [x for x in name.replace("\\", "/").split("/") if x not in ("", ".")]


def _zip_captures(names):
    """zip 안의 촬영 폴더들 (필수 4개 중 2개 이상이 같은 폴더에 있음, '' = 맨 위). macOS 가 덧붙이는 __MACOSX/ · ._ 파일은 뺌"""
    got = {}
    for n in names:
        p = _zip_parts(n)
        if not p or p[0] == "__MACOSX" or p[-1].startswith("._"):
            continue
        if len(p) >= 2 and p[-2] == "depth":
            got.setdefault("/".join(p[:-2]), set()).add("depth")
        elif p[-1] in NEED:
            got.setdefault("/".join(p[:-1]), set()).add(p[-1])
    return sorted(d for d, s in got.items() if len(s) >= 2)


def _unzip(path, info, root):
    """zip 을 root 에 풂 — 이름의 \\ 는 / 로 고쳐서 (리눅스에서 그대로 풀면 'cap\\rgb.mp4' 라는 파일 하나가 됨). 폴더 밖 경로는 CaptureError"""
    plan = []
    for i in info:                                                # 먼저 모두 확인 — 하나라도 밖을 가리키면 아무것도 풀지 않음
        p = _zip_parts(i.filename)
        target = os.path.normpath(os.path.join(root, *p)) if p else root
        try:
            inside = os.path.commonpath([root, target]) == root and not (p and os.path.isabs(i.filename.replace("\\", "/")))
        except ValueError:                                        # 윈도우에서 다른 드라이브
            inside = False
        if not inside or (target == root and not i.filename.replace("\\", "/").endswith("/")):
            raise CaptureError(f"zip 안에 폴더 밖을 가리키는 경로가 있음: {i.filename}")
        plan.append((i, target, i.filename.replace("\\", "/").endswith("/")))
    files = []
    for i, target, is_dir in plan:
        if is_dir:
            os.makedirs(target, exist_ok=True)
        else:
            files.append((i, target))
    local, handles, lock = threading.local(), [], threading.Lock()   # ZipFile 은 스레드 사이에 같이 못 씀 (읽는 자리를 나눠 가짐) → 스레드마다 손잡이 하나

    def one(a):
        i, target = a
        z = getattr(local, "z", None)
        if z is None:
            z = local.z = zipfile.ZipFile(path)
            with lock:
                handles.append(z)
        os.makedirs(os.path.dirname(target), exist_ok=True)
        with z.open(i) as s, open(target, "wb") as d:
            shutil.copyfileobj(s, d, 1 << 20)
    ex = ThreadPoolExecutor(UNZIP_THREADS)
    try:
        for _ in ex.map(one, files):                              # 첫 오류(CRC · 디스크)에서 멈춤 — 나머지는 취소
            pass
    finally:
        ex.shutdown(wait=True, cancel_futures=True)
        for z in handles:
            z.close()


def find_capture(path, work=None):
    """촬영 폴더를 찾음. zip 이면 work 에 풀고, 한 겹 아래에 들어 있으면 그 폴더. → 폴더 경로 또는 None
    촬영 폴더가 여러 개 · zip 이 깨졌거나 너무 큼 · 폴더 밖 경로 → CaptureError. zip 안 이름의 './' · '\\' 는 받음"""
    if os.path.isfile(path) and path.lower().endswith(".zip"):
        try:
            with zipfile.ZipFile(path) as z:
                info = z.infolist()
        except (zipfile.BadZipFile, OSError) as e:
            raise CaptureError(f"zip 파일을 열 수 없음 — 깨졌거나 올리기가 끝나지 않았을 수 있음 ({e})")
        caps = _zip_captures([i.filename for i in info])
        if work is None or not caps:                              # 풀지 않고 판별만
            return path if caps else None
        if len(caps) > 1:
            raise CaptureError(f"zip 안에 촬영 폴더가 여러 개임 ({', '.join(c or '(맨 위)' for c in caps[:5])}{' …' if len(caps) > 5 else ''}) — 한 번에 촬영 하나만: {ZIP_HINT}")
        size = sum(i.file_size for i in info)
        if len(info) > ZIP_MAX_FILES or size > ZIP_MAX_BYTES:
            raise CaptureError(f"zip 이 너무 큼 (파일 {len(info)}개 · 풀면 {size / 1024 ** 3:.2f} GB, 한도 {ZIP_MAX_FILES}개 · {ZIP_MAX_BYTES / 1024 ** 3:.0f} GB) — {ZIP_HINT}")
        os.makedirs(work, exist_ok=True)
        root = os.path.abspath(work)
        try:
            _unzip(path, info, root)
        except (zipfile.BadZipFile, zlib.error, OSError, EOFError) as e:   # 압축이 깨졌거나 자리가 모자람 — 이름 확인은 _unzip 이 CaptureError 로
            raise CaptureError(f"zip 을 풀지 못함 — 깨졌거나 올리기가 끝나지 않았을 수 있음 ({type(e).__name__}: {e})")
        return os.path.normpath(os.path.join(root, caps[0]))      # 이름으로 고른 폴더 (work 에 예전에 푼 것이 남아 있어도 헷갈리지 않음)
    if _looks_stray(path):
        return path
    if os.path.isdir(path):
        subs = [d for d in sorted(os.listdir(path)) if not d.startswith((".", "__MACOSX")) and _looks_stray(os.path.join(path, d))]
        if len(subs) > 1:
            raise CaptureError(f"폴더 안에 촬영 폴더가 여러 개임 ({', '.join(subs[:5])}{' …' if len(subs) > 5 else ''}) — 촬영 하나만 넣을 것")
        return os.path.join(path, subs[0]) if subs else None
    return None


def _read_odometry(p):
    """odometry.csv 를 줄마다 확인하며 읽음 → (앞 13열 배열, 각 줄의 파일 줄 번호, 오류 목록)"""
    rows, line_no, errs = [], [], []
    with open(p, encoding="utf-8", errors="replace") as f:
        lines = f.read().splitlines()
    for ln, s in enumerate(lines[1:], 2):                         # 1줄 = 머리글
        if not s.strip():
            continue
        c = s.split(",")
        if len(c) < 13:
            errs.append(f"odometry.csv {ln}번째 줄: 열이 {len(c)}개뿐 (timestamp, frame, x, y, z, qx, qy, qz, qw, fx, fy, cx, cy 13개가 있어야 함)")
        else:
            try:
                v = [float(x) for x in c[:13]]
            except ValueError:
                errs.append(f"odometry.csv {ln}번째 줄: 숫자가 아닌 값이 있음 ({s.strip()[:60]!r})")
            else:
                if np.all(np.isfinite(v)):
                    rows.append(v)
                    line_no.append(ln)
                else:
                    errs.append(f"odometry.csv {ln}번째 줄: NaN · 무한대 값이 있음")
        if len(errs) >= 3:
            errs.append("odometry.csv: 그 뒤 줄은 확인하지 않음 — 파일이 깨졌을 수 있음")
            break
    return np.array(rows, dtype=float).reshape(-1, 13), line_no, errs


def _longest_run(mask):
    """참(True)이 가장 길게 이어진 길이 (없으면 0)"""
    if not mask.any():
        return 0
    e = np.diff(np.r_[0, mask.astype(np.int8), 0])
    return int((np.nonzero(e == -1)[0] - np.nonzero(e == 1)[0]).max())


def frame_ids(src, frame_col):
    """odometry.csv 줄마다 깊이 · 신뢰도 파일 번호 → (번호 배열, "frame" | "row"). frame 열이 0 이상 정수이고 차례대로 커지면 그 번호
    (Stray Scanner 는 파일 이름이 frame 번호 — 자세 줄이 빠진 촬영에서 줄 번호로 짝지으면 그 뒤 깊이가 모두 밀림).
    그렇지 않거나, frame 번호로 짝지을 때 없는 파일이 줄 번호로 짝지을 때보다 많으면 줄 번호. 영상은 늘 줄 순서 (convert).
    stray_quality 도 이 함수로 짝지음 (같은 폴더면 같은 결과)"""
    f = np.asarray(frame_col, dtype=float).ravel()
    row = np.arange(len(f))
    if not len(f) or np.array_equal(f, row):
        return row, "frame"
    if not (np.all(np.isfinite(f)) and np.all(f >= 0) and np.all(f == np.floor(f)) and np.all(np.diff(f) > 0)):
        return row, "row"
    fid = f.astype(np.int64)
    d = os.path.join(src, "depth")
    have = set(os.listdir(d)) if os.path.isdir(d) else set()
    miss = lambda ids: sum(f"{int(i):06d}.png" not in have for i in ids)
    return (fid, "frame") if miss(fid) <= miss(row) else (row, "row")


def validate(src):
    """촬영 폴더를 변환 전에 점검 (영상은 머리 정보만 읽음, 깊이는 파일 수 · 첫 장만). → (오류 목록, 주의 목록, 정보 dict)"""
    import cv2
    errs, warns, info = [], [], {}
    miss = [f + ("/" if f == "depth" else "") for f in NEED if not (os.path.isdir if f == "depth" else os.path.isfile)(os.path.join(src, f))]
    if miss:
        return [f"촬영 폴더에 필요한 파일이 없음: {', '.join(miss)} — {ZIP_HINT}"], warns, info

    od, line_no, e = _read_odometry(os.path.join(src, "odometry.csv"))
    errs += e
    n = len(od)
    info["odometry_rows"] = n
    fid, how, gaps = None, None, False
    if not e:
        if n == 0:
            errs.append("odometry.csv 에 자세 줄이 없음")
        else:
            t = od[:, 0]
            info["duration_s"] = round(float(t[-1] - t[0]), 2)
            bad = np.nonzero(np.diff(t) <= 0)[0]
            if bad.size:
                b = bad[0] + 1
                errs.append(f"odometry.csv {line_no[b]}번째 줄: 시각이 앞 줄보다 커지지 않음 ({t[b]:.6f} ≤ {t[b - 1]:.6f}, 이런 곳 {bad.size}군데)")
            qn = np.linalg.norm(od[:, 5:9], axis=1)
            bad = np.nonzero(np.abs(qn - 1) > QUAT_TOL)[0]
            if bad.size:
                errs.append(f"odometry.csv {line_no[bad[0]]}번째 줄: 자세 사원수(qx, qy, qz, qw)의 길이가 1 이 아님 ({qn[bad[0]]:.3f}, 이런 줄 {bad.size}개)")
            if n < MIN_ROWS or t[-1] - t[0] < MIN_S:
                errs.append(f"촬영이 너무 짧음 ({t[-1] - t[0]:.1f} 초 · {n}장) — {MIN_S:.0f} 초 · {MIN_ROWS}장 이상 찍어야 함")
            fid, how = frame_ids(src, od[:, 1])
            info["depth_pairing"] = how
            gaps = how == "frame" and not np.array_equal(fid, np.arange(n))
            if gaps:
                warns.append(f"odometry.csv 의 frame 번호가 0, 1, 2 … 로 이어지지 않음 (건너뛴 번호 {int(fid[-1] - fid[0] + 1 - n)}개) — "
                             "깊이 · 신뢰도는 frame 번호의 파일로, 영상(rgb.mp4)은 줄 순서로 짝지음")
            elif how == "row":
                warns.append("odometry.csv 의 frame 번호가 0, 1, 2 … 로 이어지지 않음 — 그 번호로 짝지을 수 없어 (0 이상 정수로 차례대로 커지지 않거나 "
                             "그 번호의 깊이 파일이 더 모자람) 깊이 · 영상 모두 줄 순서로 짝지음")

    def count(sub, required):
        d = os.path.join(src, sub)
        names = {f for f in os.listdir(d) if f.endswith(".png")} if os.path.isdir(d) else None
        k = None if names is None else len(names)
        info[f"{sub}_files"] = k
        if not k:
            if required:
                errs.append(f"{sub}/ 에 깊이 파일(.png)이 없음 — 촬영이 덜 저장됐거나 폴더 일부만 묶였음 (옛 Stray Scanner 의 .npy 깊이는 못 읽음)")
            else:
                warns.append(f"{sub}/ 가 {'없음' if k is None else '비었음'} — 신뢰도로 거르지 않고 깊이를 모두 씀")
        elif n and fid is not None and len(fid) == n:            # 줄마다 짝지을 파일 번호가 있음 — 없는 파일 수 · 가장 길게 이어서 없는 장 수로 판정
            gone = np.fromiter((f"{int(i):06d}.png" not in names for i in fid), dtype=bool, count=n)
            m, run = int(gone.sum()), _longest_run(gone)
            if m:
                lim = max(COUNT_TOL, int(MISS_FRAC * n))
                msg = f"{sub}/ 에 자세(odometry.csv) frame 번호의 파일이 {m}개 없음 ({100 * m / n:.2f} %, 가장 길게 이어서 {run}장)"
                if m > lim or run > MISS_RUN:
                    errs.append(msg + f" — 전체의 {100 * MISS_FRAC:g} %({lim}개) · 이어서 {MISS_RUN}장까지만 받음. 촬영이 덜 저장됐거나 다른 촬영과 섞였음")
                else:
                    warns.append(msg + " — 그 장은 깊이 없이 넘어감")
            extra = 0 if gaps else k - (n - m)                   # frame 번호가 건너뛰는 촬영은 건너뛴 번호의 파일이 남아도 됨
            if extra > 0:
                (warns if extra <= COUNT_TOL else errs).append(f"{sub}/ 에 자세 줄에 없는 파일이 {extra}개 더 있음" + (
                    "" if extra <= COUNT_TOL else f" — {COUNT_TOL}개까지만 받음. 다른 촬영과 섞였거나 자세가 덜 저장됐음"))
        elif n and k != n:
            m = f"{sub}/ 의 파일 {k}개와 자세(odometry.csv) {n}줄의 수가 {abs(k - n)}개 다름"
            (warns if abs(k - n) <= COUNT_TOL else errs).append(m + ("" if abs(k - n) <= COUNT_TOL else f" — {COUNT_TOL}개까지만 받음. 촬영이 덜 저장됐거나 다른 촬영과 섞였음"))
        return k
    if count("depth", True):
        f0 = f"{int(fid[0]) if fid is not None and len(fid) else 0:06d}.png"
        p = os.path.join(src, "depth", f0)
        z = cv2.imread(p, cv2.IMREAD_UNCHANGED) if os.path.exists(p) else None
        if os.path.exists(p) and z is None:
            errs.append(f"depth/{f0} 를 읽지 못함 — 깨졌거나 올리기가 끝나지 않았을 수 있음")
        elif z is not None and (z.dtype != np.uint16 or z.ndim != 2):
            errs.append(f"depth/{f0} 가 16비트 깊이(mm) 한 장이 아님 ({z.dtype} · 모양 {z.shape})")
    count("confidence", False)

    cap = cv2.VideoCapture(os.path.join(src, "rgb.mp4"))
    W0, H0 = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    nv, fps = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), cap.get(cv2.CAP_PROP_FPS)
    ok = cap.isOpened() and W0 > 0 and H0 > 0
    cap.release()
    if not ok:
        errs.append("rgb.mp4 를 열 수 없음 — 깨졌거나 올리기가 끝나지 않았을 수 있음")
    else:
        info.update(video_size=[W0, H0], video_frames=nv, video_fps=round(fps, 2))
        if abs(W0 / H0 - 4 / 3) > 0.01:
            errs.append(f"rgb.mp4 크기가 4:3 이 아님 ({W0}×{H0}) — Stray Scanner 원본 영상(1920×1440)이 아니거나 다시 인코딩됨")
        if nv <= 0:
            warns.append("rgb.mp4 의 장 수를 머리 정보에서 읽지 못함 — 읽히는 데까지만 씀")
        elif n and nv < n - COUNT_TOL:
            if nv < VIDEO_MIN * n:
                errs.append(f"rgb.mp4 가 {nv}장뿐 (자세 {n}줄의 {100 * nv / n:.0f} %) — 영상이 잘렸거나 다른 촬영의 영상임")
            else:
                warns.append(f"rgb.mp4 가 자세보다 {n - nv}장 적음 ({nv} / {n}) — 뒤쪽 자세는 버림")
        elif n and nv > n + COUNT_TOL:
            warns.append(f"rgb.mp4 가 자세보다 {nv - n}장 많음 ({nv} / {n}) — 뒤쪽 영상은 버림")

    try:
        K = np.loadtxt(os.path.join(src, "camera_matrix.csv"), delimiter=",")
    except (ValueError, OSError):
        K = None
    if K is None or K.shape != (3, 3) or not np.all(np.isfinite(K)):          # assert 를 쓰지 않음 (python -O 에서 빠짐)
        errs.append("camera_matrix.csv 를 읽지 못함 — 3×3 숫자 행렬이어야 함")
    else:
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        if fx <= 0 or fy <= 0:
            errs.append(f"camera_matrix.csv 의 초점거리가 0 이하임 (fx {fx:g} · fy {fy:g})")
        if ok and not (0 < cx < W0 and 0 < cy < H0):
            errs.append(f"camera_matrix.csv 의 주점(cx {cx:g} · cy {cy:g})이 영상({W0}×{H0}) 밖임")
    return errs, warns, info


def _rot(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _quat(R):
    """회전 행렬 → (qx, qy, qz, qw)"""
    t = np.trace(R)
    if t > 0:
        s = 2 * np.sqrt(t + 1)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
        q = [0, 0, 0, (R[k, j] - R[j, k]) / s]
        q[i], q[j], q[k] = s / 4, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s
    return np.array(q)


def select(pos, R, speed, move_m, turn_deg, max_speed, start=0):
    """키프레임 고르기: 앞에 고른 장에서 move_m 넘게 움직였거나 turn_deg 넘게 돌았을 때. 너무 빨리 움직인 장(흐림)은 뺌.
    start = 처음 몇 장을 건너뜀 (촬영을 시작한 직후에는 자세가 튐 — 샘플에서 첫 0.35 초에 0.8 m)."""
    keep, fast = [start], 0
    cos_turn = np.cos(np.radians(turn_deg))
    for i in range(start + 1, len(pos)):
        k = keep[-1]
        if np.linalg.norm(pos[i] - pos[k]) < move_m and (np.trace(R[k].T @ R[i]) - 1) / 2 > cos_turn:
            continue
        if speed[i] > max_speed:
            fast += 1
            continue
        keep.append(i)
    return keep, fast


def world_z(z, T, K, sel):
    """깊이 그림(mm)의 sel 화소마다 세계 높이 (m, Z 위). T = 카메라 광학 → 세계, K = 그 그림 크기의 (fx, fy, cx, cy) — 화소 중심 기준"""
    fx, fy, cx, cy = K
    v, u = np.nonzero(sel)
    zz = z[v, u] / 1000.0
    return T[2, 0] * (u - cx) / fx * zz + T[2, 1] * (v - cy) / fy * zz + T[2, 2] * zz + T[2, 3]


def depth_keep(z, c, rule, T=None, K=None):
    """깊이(mm) · 신뢰도(없으면 None) → 쓸 화소 (bool). rule = stray_meta.json 의 depth_rule (T · K 는 hf 일 때만 씀).
    hf: 신뢰도 2 는 max_depth_m 까지 · 1 은 near_conf1_m 안이고 바닥 + floor_margin_m 보다 높을 때만 · dist: hf 에서 높이 조건을 뺀 것 ·
    min: 신뢰도 min_confidence 이상 · max_depth_m 까지 (예전 규칙). 신뢰도 그림이 없으면 min 은 max_depth_m · 다른 규칙은 near_conf1_m 까지 모두"""
    name = rule["name"]
    ok = z > 0
    if c is None:
        return ok & (z <= 1000 * rule["max_depth_m" if name == "min" else "near_conf1_m"])
    ok &= z <= 1000 * rule["max_depth_m"]
    if name == "min":
        return ok & (c >= rule["min_confidence"])
    near = ok & (c == 1) & (z <= 1000 * rule["near_conf1_m"])
    if name == "hf" and near.any():
        near[near] = world_z(z, T, K, near) > rule["floor_z_m"] + rule["floor_margin_m"]
    return (ok & (c >= 2)) | near


def _floor_along(hu, floor, lo, hi):
    """촬영이 진행되면서 바닥 높이가 얼마나 달라지나 (m): 훑은 장을 순서대로 FLOOR_ALONG_PARTS 구간으로 나눠, 구간마다 찾은 바닥 ±FLOOR_ALONG_NEAR_M 안의
    위를 향한 신뢰도 2 면 높이의 중앙값을 내고 그 최대 − 최소. hu = 훑은 장마다의 위를 향한 면 높이, (lo, hi) = 바닥을 찾는 띠. 잴 구간이 3개 미만이면 None"""
    q = np.linspace(0, len(hu), FLOOR_ALONG_PARTS + 1).astype(int)
    med = []
    for a, b in zip(q[:-1], q[1:]):
        if b <= a:
            continue
        u = np.concatenate(hu[a:b])
        u = u[(u > lo) & (u < hi) & (np.abs(u - floor) <= FLOOR_ALONG_NEAR_M)]
        if len(u) >= FLOOR_ALONG_MIN_PX:
            med.append(float(np.median(u)))
    return max(med) - min(med) if len(med) >= 3 else None


def depth_rule(src, frames, pose, K, conf_rule="hf", min_conf=1, max_depth_m=5.0, near_conf1_m=3.0, floor_margin_m=0.10, fid=None):
    """깊이 고르기 규칙 → (rule dict = stray_meta.json 의 depth_rule, 주의 문장 또는 None). hf 면 바닥 높이를 먼저 훑음 (머리말 "깊이 고르기"):
    frames(고른 키프레임 줄 번호)의 FLOOR_EVERY 장마다 신뢰도 2 화소 중 위를 향한 면 · 카메라 높이 중앙값보다 FLOOR_SEARCH_M 아래인 것의
    세계 높이 (pose(i) = 카메라 광학 → 세계, K = 깊이 그림 크기, fid = 줄 번호 → 깊이 · 신뢰도 파일 번호 — frame_ids, None 이면 줄 번호)"""
    from .stray_fix import frame_points                         # 법선 — 높이 보정이 위를 향한 면을 고를 때와 같은 계산
    if conf_rule not in CONF_RULES:
        raise ValueError(f"conf_rule 은 {CONF_RULES} 중 하나: {conf_rule!r}")
    if conf_rule == "min":
        return dict(name="min", min_confidence=int(min_conf), max_depth_m=max_depth_m), None
    rule = dict(name="hf", max_depth_m=max_depth_m, near_conf1_m=near_conf1_m, floor_margin_m=floor_margin_m, floor_z_m=None)
    if not os.path.isdir(os.path.join(src, "confidence")):       # validate 가 이미 주의를 남김
        rule["name"] = "no_confidence"
        return rule, None
    step = max(1, min(FLOOR_EVERY, len(frames) // FLOOR_MIN_FRAMES))
    hs, hu, n = [], [], 0
    for i in frames[::step]:
        f = i if fid is None else int(fid[i])
        dp, cp = (os.path.join(src, d, f"{f:06d}.png") for d in ("depth", "confidence"))
        z, c = png_cache.read(dp), png_cache.read(cp)             # 읽기 전용 배열 — 아래는 모두 새 배열을 만듦 (np.where · 비교)
        if z is None or c is None or z.ndim != 2 or c.shape != z.shape:
            continue
        n += 1
        m = (c >= 2) & (z > 0) & (z <= 1000 * max_depth_m)
        if m.any():
            T = pose(i)
            hs.append(world_z(z, T, K, m).astype(np.float32))
            Pw, nw, _ = frame_points(np.where(m, z, 0).astype(np.float32) / 1000.0, K, T, 1, max_depth_m)
            hu.append(Pw[nw[:, 2] > FLOOR_UP_NZ, 2].astype(np.float32))
    h = np.concatenate(hs) if hs else np.zeros(0, np.float32)
    u = np.concatenate(hu) if hu else np.zeros(0, np.float32)
    cam = float(np.median([pose(i)[2, 3] for i in frames])) if len(frames) else float("nan")
    lo, hi = cam - FLOOR_SEARCH_M[1], cam - FLOOR_SEARCH_M[0]
    ub = u[(u > lo) & (u < hi)]                                   # 위를 향한 신뢰도 2 면 중 바닥이 있을 띠 (천장 · 벽 · 책상 윗면 위쪽은 빠짐)
    floor, near, near_up, along = None, 0, 0, None
    if len(ub):
        cnt, edges = np.histogram(ub, np.arange(float(h.min()), hi + 2 * FLOOR_BIN_M, FLOOR_BIN_M))   # 칸 경계는 예전처럼 신뢰도 2 의 가장 낮은 높이부터
        k = int(np.argmax(cnt >= FLOOR_PEAK_FRAC * cnt.max()))    # 가장 많은 칸의 30% 이상인 가장 낮은 칸 → 그 위 10 cm 안의 봉우리
        k += int(np.argmax(cnt[k:k + 5]))
        floor = float(0.5 * (edges[k] + edges[k + 1]))
        near = int((np.abs(h - floor) <= FLOOR_BAND_M).sum())
        near_up = int((np.abs(ub - floor) <= FLOOR_BAND_M).sum())
        along = _floor_along(hu, floor, lo, hi)
        along = None if along is None else round(along, 3)      # 문턱 · 문장 · 기록이 같은 값을 보게. ±FLOOR_ALONG_NEAR_M 창 때문에 그보다 큰 차이는 작게 나옴 → 문장은 "이상"
    rule["floor"] = dict(frames=n, step=step, conf2_px=int(len(h)), floor_px=near, floor_px_pct=round(100 * near / max(len(h), 1), 1),
                         floor_z_est_m=None if floor is None else round(floor, 3), camera_above_floor_m=None if floor is None else round(cam - floor, 2),
                         camera_z_median_m=round(cam, 3) if np.isfinite(cam) else None, search_below_camera_m=list(FLOOR_SEARCH_M),
                         up_px=int(len(ub)), floor_up_px=near_up, floor_up_pct=round(100 * near_up / max(len(ub), 1), 1),
                         along_range_m=along)
    why = ("신뢰도 2 깊이가 없음" if not len(h) else
           f"카메라 높이 중앙값보다 {FLOOR_SEARCH_M[0]:g}~{FLOOR_SEARCH_M[1]:g} m 아래에 위를 향한 신뢰도 2 면이 없음" if floor is None else
           f"바닥 근처(±{100 * FLOOR_BAND_M:.0f} cm) 신뢰도 2 화소가 {near}개 뿐 (< {FLOOR_MIN_PX})" if near < FLOOR_MIN_PX else
           f"찾은 바닥 높이(±{100 * FLOOR_BAND_M:.0f} cm)가 띠 안 위를 향한 신뢰도 2 면의 {rule['floor']['floor_up_pct']}% 뿐 "
           f"(< {100 * FLOOR_MIN_SHARE:.0f}%) — " + (f"촬영 구간마다 바닥으로 보이는 높이가 {100 * along:.0f} cm 이상 다름 (촬영 중 높이가 틀어졌거나, 바닥이 기울었거나, 단 · 낮은 가구가 있는 곳)"
                                                      if along is not None and along >= FLOOR_DRIFT_M else "바닥보다 책상 · 단 같은 면이 많음")
           if near_up < FLOOR_MIN_SHARE * len(ub) else
           f"찾은 바닥이 카메라보다 {cam - floor:.2f} m 아래뿐" if cam - floor < FLOOR_BELOW_CAM_M else None)
    if why:
        rule["name"], rule["fallback_reason"] = "dist", why
        return rule, (f"바닥 높이를 찾지 못함 ({why}) — 신뢰도 1 깊이를 높이와 상관없이 {near_conf1_m:g} m 안에서 씀. "
                      "멀리 본 바닥이 두 겹으로 찍힐 수 있음")
    rule["floor_z_m"] = round(floor, 3)                         # 규칙은 반올림한 값으로 — stray_quality 가 같은 값을 읽음
    return rule, None


def _open_video(path):
    """rgb.mp4 열기 → (cap, 디코딩 방식 "hw" | "cpu"). S2S_HWDEC 가 "0" 이 아니면 하드웨어 디코딩(D3D11 · VAAPI … 있는 것 아무거나)을 먼저 — 이 PC 내장 그래픽에서
    변환 129 → 50 s (12/9 이 PC). 못 열거나 실제로는 CPU 로 돌아갔으면 보통처럼 연다. 화소는 CPU 디코딩과 조금 다름 (원래 크기에서 평균 0.4/255 · 최대 21, 줄인 jpg 에서 평균 1.0 — YUV → BGR 변환 경로가 달라서):
    키프레임 색은 보기용 · 텍스처용이라 되고, 형상(깊이 · 자세 · 키프레임 번호)은 영상과 상관없어 같음. 바이트까지 같은 결과가 필요하면 S2S_HWDEC=0"""
    import cv2
    if os.environ.get("S2S_HWDEC", "1") != "0":
        cap = cv2.VideoCapture(path, cv2.CAP_FFMPEG, [cv2.CAP_PROP_HW_ACCELERATION, cv2.VIDEO_ACCELERATION_ANY])
        if cap.isOpened() and cap.get(cv2.CAP_PROP_FRAME_WIDTH) > 0 and int(cap.get(cv2.CAP_PROP_HW_ACCELERATION)) != cv2.VIDEO_ACCELERATION_NONE:
            return cap, "hw"
        cap.release()
    return cv2.VideoCapture(path), "cpu"


def _video_table(path):
    """mp4 의 프레임 시각표 (표시 순서, 첫 장 0 · ms) — moov 의 stts(길이) · ctts(표시 차례) 만 읽음 (디코딩 없이 수십 ms). 못 읽으면 None.
    나눠 읽을 때 구간의 디코더가 실제로 어느 장에 섰는지 알아내는 열쇠: OpenCV 가 grab 뒤에 주는 POS_MSEC 과 같은 값 (인문대 4 층 30 fps 4,313 장 · 가변 간격 시험 영상 모두 0.000 ms 차이)"""
    import struct
    try:
        with open(path, "rb") as f:
            size = os.fstat(f.fileno()).st_size

            def boxes(a, b):
                while a + 8 <= b:
                    f.seek(a)
                    n, typ = struct.unpack(">I4s", f.read(8))
                    hdr = 8
                    if n == 1:
                        n, hdr = struct.unpack(">Q", f.read(8))[0], 16
                    elif n == 0:
                        n = b - a
                    if n < hdr:
                        return
                    yield typ, a + hdr, a + n
                    a += n

            def table(a, b):
                return np.frombuffer(f.read(b - a), dtype=">u4")

            for typ, a, b in boxes(0, size):
                if typ != b"moov":
                    continue
                for t2, a2, b2 in boxes(a, b):
                    if t2 != b"trak":
                        continue
                    found = {}

                    def walk(a, b):
                        for t3, a3, b3 in boxes(a, b):
                            if t3 in (b"mdia", b"minf", b"stbl"):
                                walk(a3, b3)
                            elif t3 in (b"hdlr", b"mdhd", b"stts", b"ctts"):
                                found[t3] = (a3, b3)
                    walk(a2, b2)
                    if b"hdlr" not in found or b"mdhd" not in found or b"stts" not in found:
                        continue
                    f.seek(found[b"hdlr"][0] + 8)
                    if f.read(4) != b"vide":
                        continue
                    a3, _ = found[b"mdhd"]
                    f.seek(a3)
                    ver = f.read(1)[0]
                    f.seek(a3 + (20 if ver == 1 else 12))
                    timescale = struct.unpack(">I", f.read(4))[0]
                    a3, b3 = found[b"stts"]
                    f.seek(a3 + 4)
                    cnt = struct.unpack(">I", f.read(4))[0]
                    ent = table(a3 + 8, min(b3, a3 + 8 + 8 * cnt)).reshape(-1, 2).astype(np.int64)
                    dur = np.repeat(ent[:, 1], ent[:, 0])
                    pts = np.concatenate([[0], np.cumsum(dur)[:-1]])
                    if b"ctts" in found:                           # B 프레임: 표시 차례가 디코딩 차례와 다름 → 표시 시각으로 바꿔 정렬
                        a3, b3 = found[b"ctts"]
                        f.seek(a3 + 4)
                        cnt = struct.unpack(">I", f.read(4))[0]
                        ent = table(a3 + 8, min(b3, a3 + 8 + 8 * cnt)).reshape(-1, 2)
                        off = np.repeat(ent[:, 1].astype(np.int32).astype(np.int64), ent[:, 0].astype(np.int64))
                        pts = np.sort(pts + off[:len(pts)])
                    if len(pts) < 2 or timescale <= 0:
                        return None
                    return (pts - pts[0]) * (1000.0 / timescale)
    except (OSError, ValueError, struct.error):
        return None
    return None


class DecodeMisaligned(CaptureError):
    """영상을 나눠 읽은 구간이 시각표와 다른 자리에 섰거나(찾아가기 · 디코더가 장을 건너뜀) 경계 프레임이 안 맞음 — 부른 쪽이 차례로(구간 1) 다시 돌림 (결과는 같음)"""


class ColorMissing(CaptureError):
    """Converter 가 번호를 매긴 키프레임에 영상 색이 없음 (영상이 자세 줄보다 짧음 · 디코딩 실패). 차례로 돌 때는 그 장을 조용히 뺐지만,
    메쉬 단계가 번호를 이미 쓰는 중이면 뺄 수 없음 → 부른 쪽이 convert() 로 차례로 다시 돌림 (결과는 같음)"""


def convert(src, out, width=None, min_conf=1, move_m=0.05, turn_deg=5.0, max_speed=1.5, max_depth_m=5.0, skip_s=1.0, log=print, max_keyframes=None,
            conf_rule="hf", near_conf1_m=3.0, floor_margin_m=0.10):
    """촬영 폴더 src → 맵 폴더 out. → 요약 dict (stray_meta.json 과 같음). 자료가 잘못됐으면 CaptureError (무엇이 잘못됐는지 한국어로)
    conf_rule = 깊이 고르기 (머리말): "hf" (기본 — max_depth_m · near_conf1_m · floor_margin_m) · "min" (예전 — 신뢰도 min_conf 이상)
    = Converter 의 depth() → start_color() → finish() 를 차례로 (엔진은 색 꺼내기와 메쉬 만들기를 겹치려고 셋을 따로 부름)"""
    for seq in (False, True):
        cv = Converter(src, out, width, min_conf, move_m, turn_deg, max_speed, max_depth_m, skip_s, log, max_keyframes, conf_rule, near_conf1_m, floor_margin_m, sequential=seq)
        try:
            cv.depth()
            cv.start_color()
            return cv.finish()
        except DecodeMisaligned as e:                              # 드묾: 나눠 읽은 자리가 어긋남 → 차례로 다시 (결과는 같음)
            log(f"[stray] 영상을 나눠 읽은 자리가 어긋나 차례로 다시 읽음 — {e}")
            cv.abort()


class Converter:
    """촬영 폴더 → 맵 폴더를 두 단계로 (experiments/engine_speed 5 장 — 엔진이 색 꺼내기와 되돌아온 자리 · 자세 보정 · TSDF 를 겹침):
      depth()        깊이 · 자세만으로 키프레임을 고르고 번호(kid)를 매겨 keyframes/depth · calib 와 trajectory_camera_optical.txt 까지 씀 (영상은 안 읽음, 몇 초)
      start_color()  영상을 디코딩해 keyframes/rgb · full 의 jpg 를 뒤 스레드에서 씀 — wait_color(kid) 로 장마다 기다림
      finish()       색이 다 나오길 기다리고 stray_meta.json 을 씀 → 요약 dict
    번호 · 통계는 깊이만으로 정해지고 색은 그 번호의 파일일 뿐이라, 결과는 차례로 돌 때(convert)와 같음. 예외 하나: 영상에 색이 없는 키프레임
    (영상이 자세 줄보다 짧거나 디코딩 실패 — 차례로 돌 때는 그 장을 빼고 번호를 매김) — finish(strict=False, convert 의 기본) 는 그 장을 빼고 번호를
    다시 매겨 같은 결과를 내고, strict=True (엔진 — 메쉬 단계가 번호를 이미 씀) 는 ColorMissing 을 내서 부른 쪽이 차례로 다시 돌리게 함"""

    def __init__(self, src, out, width=None, min_conf=1, move_m=0.05, turn_deg=5.0, max_speed=1.5, max_depth_m=5.0, skip_s=1.0, log=print,
                 max_keyframes=None, conf_rule="hf", near_conf1_m=3.0, floor_margin_m=0.10, sequential=False):
        self.src, self.out, self.width, self.min_conf, self.move_m, self.turn_deg = src, out, width, min_conf, move_m, turn_deg
        self.seq = sequential                                      # True 면 영상을 나누지 않고 차례로 (나눠 읽기가 어긋났을 때 다시 돌리는 길)
        self.max_speed, self.max_depth_m, self.skip_s, self.log, self.max_keyframes = max_speed, max_depth_m, skip_s, log, max_keyframes
        self.conf_rule, self.near_conf1_m, self.floor_margin_m = conf_rule, near_conf1_m, floor_margin_m
        self.keep_full = os.environ.get("S2S_KEEP_FULL", "1") != "0"   # 원래 크기 키프레임도 남김 (텍스처 단계가 영상을 다시 풀지 않게)
        self.shift = os.environ.get("S2S_COLOR_SHIFT", "-1") != "0"    # 줄 i 의 색 = 영상 프레임 i-1 (_color_one 의 설명)
        self.rows, self.kid_of, self.stats, self.unread, self.warns = [], {}, [], [], []
        self._color_done, self._cv, self._err, self._color_finished, self._thread = set(), threading.Condition(), None, False, None
        self._stop, self.dec, self.full_rows, self.frames_read, self.edge_ok = threading.Event(), dict(i=0, err=None, edge={}, skipped=[]), {}, 0, None
        self._mq, self._proc, self.chunks, self.landed = None, None, 1, {}

    # ── 1 단계: 깊이 · 자세 ─────────────────────────────────────────
    def depth(self):
        """키프레임 고르기 · 깊이 규칙 · 장마다 깊이 고르기 → keyframes/depth · calib · trajectory_camera_optical.txt. → 키프레임 수"""
        import cv2
        src, out, log = self.src, self.out, self.log
        for f in STALE:                                            # 예전 결과 — 중간에 멈춰도 끝난 변환으로 보이지 않게 (--resume 은 stray_meta.json 을 봄)
            p = os.path.join(out, f)
            if os.path.lexists(p):
                os.remove(p)
        if not src or not os.path.isdir(src):
            raise CaptureError(f"Stray Scanner 촬영 폴더를 찾지 못함 — {ZIP_HINT}")
        errs, warns, info = validate(src)
        if errs:
            raise CaptureError("촬영 자료에 문제가 있어 변환하지 않음: " + " / ".join(errs))
        for w in warns:
            log(f"[stray] 주의: {w}")
        self.warns, self.info = warns, info
        od = np.atleast_2d(np.genfromtxt(os.path.join(src, "odometry.csv"), delimiter=",", skip_header=1, usecols=range(13)))
        K = np.loadtxt(os.path.join(src, "camera_matrix.csv"), delimiter=",")
        cap, self.decode = _open_video(os.path.join(src, "rgb.mp4"))
        W0, H0 = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.n_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))     # 컨테이너가 말하는 장 수 (디코딩 없이 바로 나옴)
        cap.release()                                              # 크기만 봄 — 디코딩은 색 단계(프로세스)가 다시 엶
        if len(od) < 2 or W0 == 0:
            raise CaptureError("촬영 자료를 읽지 못함 (odometry.csv 가 비었거나 rgb.mp4 를 열 수 없음)")
        self.n_od = len(od)
        self.fid, self.pairing = frame_ids(src, od[:, 1])          # 줄 번호 → 깊이 · 신뢰도 파일 번호 (영상은 줄 순서)
        dfirst = sorted(f for f in os.listdir(os.path.join(src, "depth")) if f.endswith(".png"))[0]
        z0 = png_cache.read(os.path.join(src, "depth", dfirst))
        if z0 is None or z0.ndim != 2 or z0.dtype != np.uint16:
            raise CaptureError(f"depth/{dfirst} 를 " + ("읽지 못함 — 깨졌거나 올리기가 끝나지 않았을 수 있음" if z0 is None else
                                                     f"16비트 깊이(mm) 한 장으로 읽지 못함 ({z0.dtype} · 모양 {z0.shape})"))
        DW, DH = z0.shape[1], z0.shape[0]                          # 깊이 원래 크기 (아이폰 256×192)
        if self.width is None:                                     # 기본: 깊이 원래 크기로 저장 — 깊이 정보가 이 크기라 키워도 형상은 같고 합치기만 느려짐 (11/24 측정: 메쉬 차이 중앙 0.4 mm, 합치기 약 2배 빠름)
            W, H = DW, DH
        else:
            W, H = self.width, int(round(H0 * self.width / W0))
        sx, sy = W / W0, H / H0
        fx, fy = K[0, 0] * sx, K[1, 1] * sy
        cx, cy = (K[0, 2] + 0.5) * sx - 0.5, (K[1, 2] + 0.5) * sy - 0.5   # 화소 중심 기준 (stray_quality._intr 와 같음). 256 에서 c·s 로 하면 0.4 px 어긋남
        self.size, self.size0, self.depth_size, self.intr = (W, H), (W0, H0), (DW, DH), (fx, fy, cx, cy)
        self.MID = (960, int(round(H0 * 960 / W0)))                # 색을 크게 줄일 때는 두 번에 나눠 줄임 (한 번에 1920 → 256 보다 2배 빠르고 색 차이 0.2/255)

        t, pos = od[:, 0], od[:, 2:5]
        R = np.array([_rot(q) for q in od[:, 5:9]])
        step = np.r_[0, np.linalg.norm(np.diff(pos, axis=0), axis=1)]
        dt = np.r_[1, np.maximum(np.diff(t), 1e-3)]
        speed = np.convolve(step / dt, np.ones(5) / 5, mode="same")   # 프레임 5장 평균 속력 (m/s)
        start = int(min(np.searchsorted(t, t[0] + self.skip_s), len(od) - 2))
        move_m, turn_deg, max_speed = self.move_m, self.turn_deg, self.max_speed
        keep, fast = select(pos, R, speed, move_m, turn_deg, max_speed, start)
        cap_n, widen = MAX_KEYFRAMES if self.max_keyframes is None else self.max_keyframes, 1.0
        if cap_n and len(keep) > cap_n:                            # 긴 촬영: 움직임 · 회전 간격을 같이 넓혀 상한에 가장 가깝게 (이분 탐색 — 1.2배씩 넓히면 상한보다 15% 넘게 적게 고를 수 있었음)
            lo, hi = 1.0, 1.0
            while hi < 32:
                hi *= 1.5
                k2, f2 = select(pos, R, speed, move_m * hi, turn_deg * hi, max_speed, start)
                if len(k2) <= cap_n:
                    break
            best = (hi, k2, f2)
            for _ in range(12):
                mid = (lo + hi) / 2
                k2, f2 = select(pos, R, speed, move_m * mid, turn_deg * mid, max_speed, start)
                if len(k2) <= cap_n:
                    hi, best = mid, (mid, k2, f2)
                else:
                    lo = mid
            widen, keep, fast = best
        if widen > 1:
            warns.append(f"촬영이 길어 키프레임 간격을 {widen:.2f}배 넓힘 ({move_m * widen * 100:.0f} cm · {turn_deg * widen:.1f}°, 상한 {cap_n}장) — 처리 시간을 줄이려는 것")
            log(f"[stray] {warns[-1]}")
        # 영상에 없는 줄은 번호를 매기기 전에 뺌 — 색을 차례로 꺼내던 때는 grab 이 실패한 줄을 조용히 뺐고(결과 같음), 겹칠 때는 끝에 가서야 알아 메쉬를 다시 돌려야 했음
        # (인문대 4 층 15 fps: 입력 50 → 106 s, 12/10). Stray 영상은 컨테이너 장 수 = 자세 줄 수인데 디코더(CPU · 하드웨어 모두)는 한 장 덜 냄 (촬영본 9 개 모두) → 그 한 장도 뺌.
        # 그래도 색이 없는 줄이 나오면(장 수가 다르게 어긋난 영상) ColorMissing → 부른 쪽이 번호를 다시 매기고 메쉬만 다시 (stages.s_input)
        avail = self.n_frames - 1 if self.n_frames == len(od) else self.n_frames
        short = [i for i in keep if i >= avail]
        if short:
            keep = [i for i in keep if i < avail]
            log(f"[stray] 영상이 자세 줄보다 짧아 끝의 키프레임 {len(short)}장을 뺌 (영상 {avail}장 · 자세 {len(od)}줄)")
        self.od, self.t, self.pos, self.R, self.step, self.speed, self.keep_set, self.fast, self.cap_n, self.widen = od, t, pos, R, step, speed, set(keep), fast, cap_n, widen

        s_dx, s_dy = DW / W0, DH / H0                            # 깊이 그림 크기의 내부 파라미터 (화소 중심 기준) — 기본(키프레임 = 깊이 원래 크기)이면 calib 에 쓰는 값과 같음
        self.Kd = (K[0, 0] * s_dx, K[1, 1] * s_dy, (K[0, 2] + 0.5) * s_dx - 0.5, (K[1, 2] + 0.5) * s_dy - 0.5)
        self.rule, why = depth_rule(src, keep, self.pose, self.Kd, self.conf_rule, self.min_conf, self.max_depth_m, self.near_conf1_m, self.floor_margin_m, fid=self.fid)
        if why:
            warns.append(why)
            log(f"[stray] 주의: {why}")

        for sub in ("rgb", "depth", "calib", "full"):
            d = os.path.join(out, "keyframes", sub)
            shutil.rmtree(d, ignore_errors=True)                  # full 은 안 남길 때도 지움 — 예전 것이 섞이지 않게
            if sub != "full" or self.keep_full:
                os.makedirs(d)
        self.kf = os.path.join(out, "keyframes")
        order = sorted(self.keep_set)
        with ThreadPoolExecutor(WORKERS) as ex:                    # 장마다 깊이 · 신뢰도 읽고 고르고 png 로 — 키프레임 차례로 마무리 (번호 · 통계가 차례로 돌 때와 같음)
            futs = collections.deque()
            for i in order:
                futs.append(ex.submit(self._depth_one, i))
                if len(futs) > 4 * WORKERS:
                    self._finish_depth(*futs.popleft().result())
            while futs:
                self._finish_depth(*futs.popleft().result())
        if self.unread:
            warns.append(f"깊이 파일 {len(self.unread)}개를 읽지 못해 그 키프레임을 뺌 (첫 파일 depth/{self.unread[0]}) — 깨졌거나 올리기가 끝나지 않았을 수 있음")
            log(f"[stray] 주의: {warns[-1]}")
        if len(self.rows) < 2:
            raise CaptureError("쓸 수 있는 장이 2장 미만임 — 깊이 파일 이름(depth/000000.png …)이 자세 줄과 맞지 않거나 카메라가 거의 움직이지 않음")
        self._write_trajectory()
        return len(self.rows)

    def pose(self, i):                                             # 카메라 광학 → 세계 (Z 위) — 깊이를 고르기 전에 씀 (hf 규칙의 높이)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.R[i], self.pos[i]
        return Y_UP_TO_Z_UP @ T

    def _depth_one(self, i):
        """키프레임 한 장의 깊이 (스레드 풀) — 깊이 · 신뢰도 읽고 고르고 png 로 인코딩. 파일 번호(kid)는 앞 장의 깊이가 읽혔는지에 달려서 여기서 모름 →
        바이트를 돌려주고 _finish_depth 가 키프레임 순서대로 번호를 매겨 씀. → (i, 결과 dict 또는 None, 깊이 파일이 있는데 깨졌나)"""
        import cv2
        (W, H), (DW, DH) = self.size, self.depth_size
        name = f"{int(self.fid[i]):06d}.png"
        dp = os.path.join(self.src, "depth", name)
        z = png_cache.read(dp)                                    # 읽기 전용 — 고칠 때는 np.where 로 새 배열
        if z is None:
            return i, None, os.path.exists(dp)
        if z.shape != (DH, DW) or z.dtype != np.uint16:
            raise CaptureError(f"depth/{name} 의 크기 · 형식({z.shape} {z.dtype})이 첫 장({DH}×{DW} 16비트)과 다름 — 깨졌거나 다른 촬영과 섞였음")
        T = self.pose(i)
        c = png_cache.read(os.path.join(self.src, "confidence", name))   # 없으면 None (cv2 를 부르지 않아 경고도 없음)
        if c is not None and c.shape != z.shape:
            raise CaptureError(f"confidence/{name} 의 크기 {c.shape} 가 깊이 {z.shape} 와 다름 — 깨졌거나 다른 촬영과 섞였음")
        k_px = depth_keep(z, c, self.rule, T, self.Kd)
        ok_px = (z > 0) & (z <= self.max_depth_m * 1000)          # 쓸 수 있는 깊이 = 신뢰도 1 이상 · max_depth_m 안 (규칙과 상관없이 — 촬영 상태)
        hist = None
        if c is not None:
            hist = (np.bincount(c.ravel(), minlength=3)[:3], np.bincount(c[k_px].ravel(), minlength=3)[:3])
            ok_px &= c >= 1
        z = np.where(k_px, z, 0).astype(np.uint16)
        if z.shape[1] != W or z.shape[0] != H:                     # 키울 때는 가까운 값 그대로 — 섞으면 물체 가장자리에 없는 점이 생김
            z = cv2.resize(z, (W, H), interpolation=cv2.INTER_NEAREST)
        return i, dict(T=T, hist=hist, valid=float(ok_px.mean()), used=float(k_px.mean()), png=cv2.imencode(".png", z)[1]), False

    def _finish_depth(self, i, r, broken):
        """끝난 장을 키프레임 순서대로 받아 번호를 매기고 깊이 · 내부 파라미터를 씀"""
        if r is None:
            if broken:
                self.unread.append(f"{int(self.fid[i]):06d}.png")  # 깨진 깊이 파일 — 그 장만 빼고 주의
            return
        kid = len(self.rows) + 1
        (W, H), (fx, fy, cx, cy) = self.size, self.intr
        with open(os.path.join(self.kf, "depth", f"{kid}.png"), "wb") as f:
            f.write(r["png"])
        with open(os.path.join(self.kf, "calib", f"{kid}.yaml"), "w", encoding="utf-8") as f:
            f.write(CALIB.format(id=kid, w=W, h=H, fx=fx, fy=fy, cx=cx, cy=cy))
        T = r["T"]
        self.rows.append((self.t[i], *T[:3, 3], *_quat(T[:3, :3]), kid))
        self.stats.append((r["hist"], r["valid"], r["used"]))
        self.kid_of[i] = kid

    def _write_trajectory(self):
        _write_text(os.path.join(self.out, "trajectory_camera_optical.txt"),
                    "# timestamp x y z qx qy qz qw id  (카메라 광학 좌표계 -> 세계. 세계 = 아이폰이 잡은 좌표를 Z 위로 돌린 것, m)" + chr(10)
                    + "".join(" ".join(f"{v:.6f}" for v in r[:8]) + f" {r[8]}" + chr(10) for r in self.rows))

    # ── 2 단계: 영상 색 (뒤 프로세스) ────────────────────────────────
    STATE = ("src", "out", "kf", "keep_set", "kid_of", "size", "MID", "keep_full", "shift", "n_od", "decode", "seq")   # 색 프로세스에 넘기는 것

    def start_color(self):
        """영상 디코딩 + 장마다 jpg 쓰기를 뒤에서 시작 — 기본은 **따로 띄운 프로세스** (S2S_COLOR_PROC=0 이면 이 프로세스의 스레드).
        스레드로 하면 cv2 가 GIL 을 놓아도 스레드 8 개가 GIL 을 계속 다투어 같은 프로세스의 파이썬 일(맵 읽기 · 자세 보정 · 합치기)이 3~20 배 느려짐
        (복지관 3 층: read_map 0.5 → 10 s · 자세 보정 3 → 17 s, 12/10). 프로세스면 GIL 이 따로라 겹침이 됨. 끝난 장 번호는 큐로 받음"""
        if self._thread is not None:
            return
        if os.environ.get("S2S_COLOR_PROC", "1") != "0":
            import multiprocessing
            mp = multiprocessing.get_context("spawn")
            self._mq = mp.Queue()
            state = {k: getattr(self, k) for k in self.STATE}
            self._proc = mp.Process(target=_color_child, args=(state, self._mq), name="stray-color", daemon=True)
            self._proc.start()
            self._thread = threading.Thread(target=self._listen, name="stray-color-listen", daemon=True)
        else:
            self._thread = threading.Thread(target=self._color_loop, name="stray-color", daemon=True)
        self._thread.start()

    def _listen(self):
        """색 프로세스가 큐로 보내는 것을 받음: 끝난 장 번호(int) · 마지막 ("end", 요약). 프로세스가 요약 없이 죽으면 오류"""
        import queue as _queue
        end = None
        try:
            while True:
                try:
                    item = self._mq.get(timeout=0.5)
                except _queue.Empty:
                    if not self._proc.is_alive():
                        try:                                      # 죽은 뒤 큐에 남은 것
                            item = self._mq.get(timeout=1.0)
                        except _queue.Empty:
                            self._err = CaptureError(f"영상 색을 꺼내는 프로세스가 멈춤 (종료 코드 {self._proc.exitcode})")
                            break
                    else:
                        continue
                if isinstance(item, tuple):
                    end = item[1]
                    break
                with self._cv:
                    self._color_done.add(item)
                    self._cv.notify_all()
            if end is not None:
                self.frames_read, self.edge_ok, self.full_rows, self.chunks, self.decode = end["frames_read"], end["edge_ok"], end["full_rows"], end["chunks"], end["decode"]
                self.landed = end.get("landed", {})
                if end["err"] is not None:
                    self._err = DecodeMisaligned(end["err"]) if end.get("misaligned") else CaptureError(end["err"])
        finally:
            with self._cv:
                self._color_finished = True
                self._cv.notify_all()
            self._proc.join(5)

    def _color_one(self, i, bgr, crow):
        """키프레임 한 장의 색 (스레드 풀) — 원래 크기 jpg · 줄인 jpg 를 인코딩해 그 번호의 파일로 바로 씀 (차례로 돌 때는 main 이 썼음 — 0.5 MB 파일 쓰기가 main 을 막아 디코더가 섰음).
        bgr = 이 줄의 색으로 쓸 영상 프레임(번호 crow) — 기본은 i-1: 사진이 깊이 · 자세보다 한 프레임 늦음 (experiments/visual_quality/one_frame, 2026-12-10 다시 잼:
        빨리 돌던 142 장 중 74 장이 i-1 에 가장 잘 맞고 i 는 16 장). 키프레임 색(rgb/)과 원래 크기(keyframes/full) 모두 이 프레임. S2S_COLOR_SHIFT=0 이면 예전처럼 i"""
        import cv2
        kid = self.kid_of.get(i)
        if kid is None:                                            # 깊이를 못 읽어 뺀 장 — 색도 안 씀
            return
        (W, H), MID = self.size, self.MID
        if self.keep_full:
            full = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, FULL_QUALITY])[1]   # 디코딩한 그대로 (BGR · 줄이지 않음)
            with open(os.path.join(self.kf, "full", f"{kid}.jpg"), "wb") as f:
                f.write(full)
        if W < MID[0] < bgr.shape[1]:
            bgr = cv2.resize(bgr, MID, interpolation=cv2.INTER_AREA)
        jpg = cv2.imencode(".jpg", cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 92])[1]
        with open(os.path.join(self.kf, "rgb", f"{kid}.jpg"), "wb") as f:
            f.write(jpg)
        with self._cv:
            self.full_rows[kid] = int(crow) if self.keep_full else None
            self._color_done.add(kid)
            self._cv.notify_all()
        if self._mq is not None:                                   # 색 프로세스 안 — 주 프로세스에 알림
            self._mq.put(kid)

    def _land(self, cap_, want, tag):
        """구간 시작: 프레임 want 로 찾아가 실제로 어느 장에 섰는지 시각표로 알아냄 → (선 장 번호, 그 장은 이미 grab 됨). 프레임이 빠진(가변 간격) 영상은 번호로
        찾아가면 앞에 서므로(12/10 인문대 2 층: 19 장 앞 → 키프레임 1,101 장의 색이 다른 장) 선 자리부터 want 까지는 그냥 읽어 넘김. 뒤에 섰으면 더 앞으로 다시 (4 번까지)"""
        import cv2
        dec = self.dec
        table, tol = dec["table"], dec["tol"]
        if not dec["off_ev"].wait(300) or self._stop.is_set():
            raise DecodeMisaligned("구간 0 이 첫 장을 읽지 못함")
        off, back = dec["off"], 0
        for _ in range(4):
            cap_.set(cv2.CAP_PROP_POS_FRAMES, max(0, want - back))
            if not cap_.grab():
                raise DecodeMisaligned(f"{want} 프레임 근처를 읽지 못함")
            p = cap_.get(cv2.CAP_PROP_POS_MSEC) - off
            j = int(np.searchsorted(table, p))
            cands = [c for c in (j - 1, j) if 0 <= c < len(table)]
            j = min(cands, key=lambda c: abs(float(table[c]) - p)) if cands else None
            if j is None or abs(float(table[j]) - p) > tol:
                raise DecodeMisaligned(f"{want} 프레임으로 찾아간 자리의 시각 {p:.1f} ms 가 영상 시각표에 없음")
            if j <= want:
                dec["landed"][tag] = [int(want), int(j)]
                return j
            back = (j - want) + 30 * (1 + back // 30)             # 뒤에 섰음 (드묾) — 그만큼 + 1 초 앞으로
        raise DecodeMisaligned(f"{want} 프레임으로 찾아갔는데 자꾸 뒤에 섬 ({j})")

    def _decode_range(self, cap_, a, b, tag, q):
        """영상 프레임 [a, b) 를 차례로 읽어(건너뛰어 읽으면 빈 장이 나옴) 고른 장만 줄에 넣음. 디코딩(ffmpeg · 하드웨어)은 GIL 을 놓아 풀과 겹침.
        a > 0 이면 a-1 로 찾아가 시작 (앞 프레임이 색이 되므로) — 실제로 선 자리는 _land 가 시각표로 잡음. 구간이 둘 이상이면 장마다 POS_MSEC 을 시각표와 견줘
        (디코더가 장을 건너뛰면 번호가 밀리므로) 어긋나는 순간 DecodeMisaligned. 구간의 마지막 프레임(b-1)은 늘 꺼내 edge 에 둠 — 다음 구간의 시작 프레임과 같은지 _edge_check 가 비교"""
        import cv2
        keep_set, shift, stop, dec = self.keep_set, self.shift, self._stop, self.dec
        table, tol = dec["table"], dec["tol"]

        def put(x):
            while not stop.is_set():                              # main 이 멈췄으면(오류) 꽉 찬 줄에서 영원히 기다리지 않게
                try:
                    q.put(x, timeout=0.2)
                    return
                except queue.Full:
                    pass
        i, held, n, grabbed = max(0, a - 1), None, 0, False        # 앞 프레임부터 (색 · 경계 확인용)
        try:
            if i > 0:
                if table is None:
                    cap_.set(cv2.CAP_PROP_POS_FRAMES, i)
                    at = int(cap_.get(cv2.CAP_PROP_POS_FRAMES))
                    if at != i:
                        raise CaptureError(f"영상을 {i} 프레임으로 찾아가지 못함 ({at})")
                else:
                    i, grabbed = self._land(cap_, i, tag), True   # 선 자리 (i 이하) — 그 장은 이미 grab 됨
            off = dec["off"]
            while not stop.is_set() and i < b and (grabbed or cap_.grab()):
                grabbed = False
                if table is not None:
                    p = cap_.get(cv2.CAP_PROP_POS_MSEC)
                    if i == 0 and a == 0:                          # 구간 0 의 첫 장 = 영상의 시각 기준 (컨테이너 시작 시각이 0 이 아닐 수 있음)
                        off = dec["off"] = p - float(table[0])
                        dec["off_ev"].set()
                    if i >= len(table) or abs(p - off - float(table[i])) > tol:
                        raise DecodeMisaligned(f"구간 {tag} 의 {i} 번째 장 시각 {p - off:.1f} ms 가 시각표({float(table[i]) if i < len(table) else '끝'}) 와 다름 — 디코더가 장을 건너뛰었을 수 있음")
                now, nxt = i >= a and i in keep_set, shift and (i + 1) in keep_set and i + 1 < b
                last = i == b - 1 or (i == a - 1)
                f = None
                if nxt or last or (now and held is None):
                    ok, f = cap_.retrieve()
                    if not ok:
                        f = None
                if last and f is not None:
                    dec["edge"][(tag, i)] = f
                if now:
                    if shift and held is not None:
                        put((i, held, i - 1))
                    elif f is not None:
                        put((i, f, i))                            # 첫 줄처럼 앞 프레임이 없으면(또는 S2S_COLOR_SHIFT=0) 자기 프레임
                    else:
                        dec["skipped"].append(i)                  # 꺼내지 못한 장 — 차례로 돌 때는 조용히 빠졌음 (finish 가 처리)
                held = f if nxt else None
                if i >= a:
                    n += 1                                        # frames_read — 구간 앞의 한 장(a-1, 색 · 경계용)은 세지 않음 (차례로 읽을 때와 같은 수)
                i += 1
        except BaseException as e:                                # 디코딩 오류는 finish 가 다시 냄
            dec["err"] = e
            stop.set()                                            # 다른 구간도 세움 (한 구간이 틀리면 전체를 다시 읽어야 함)
        finally:
            dec["i"] += n
            if a == 0 and dec.get("off_ev") is not None:
                dec["off_ev"].set()                               # 첫 장을 못 읽었어도 다른 구간이 기다리다 멈추지 않게 (그쪽은 어긋남 오류로 끝남)
            try:
                q.put(None, timeout=0.2)                          # 끝 표시 — 오류로 멈춘 뒤에도 한 번은 넣음 (_color_loop 가 깨어나게. 줄이 꽉 찼으면 그쪽이 stop 을 보고 나감)
            except queue.Full:
                pass

    def _color_loop(self):
        """뒤 스레드: 디코딩 스레드(구간마다 하나)가 넣는 장을 풀에 맡김. 끝나면(오류여도) _color_finished"""
        import cv2  # noqa: F401 — 풀 스레드가 처음 부르기 전에 읽어 둠
        n_od, src = self.n_od, self.src
        # 영상을 앞뒤 구간으로 나눠 디코더 여럿이 동시에 (S2S_DECODE_CHUNKS, 기본 1 = 차례로) — 하드웨어 디코딩은 장을 꺼내는(retrieve) 20 ms 가, CPU 디코딩은 디코딩 자체가
        # 구간마다 따로 돌아 인문대 30 fps 1,524 장 34.5 → 13.8 s (experiments/engine_speed 7 장). 번호로 찾아가면 프레임이 빠진 영상에서 앞에 서므로(12/10 인문대 2 층 19 장)
        # 실제 자리는 mp4 의 시각표(_video_table)로 잡고(_land), 장마다 시각을 견주며(_decode_range), 경계 프레임도 견줌(_edge_check). 하나라도 어긋나면 DecodeMisaligned →
        # 부른 쪽이 차례로 다시 읽음 (결과는 같음). 시각표를 못 읽는 영상은 차례로
        chunks = DECODE_CHUNKS if n_od >= DECODE_MIN_FRAMES and not getattr(self, "seq", False) else 1
        chunks = max(1, min(chunks, 4))
        table = _video_table(os.path.join(src, "rgb.mp4")) if chunks > 1 else None
        if chunks > 1 and table is None:
            chunks = 1
        self.chunks = chunks
        self.dec.update(table=table, tol=None, off=0.0, off_ev=threading.Event(), landed={})
        if table is not None:
            self.dec["tol"] = max(0.5, 0.25 * float(np.median(np.diff(table))))   # 프레임 간격의 1/4 (30 fps 면 8 ms) — 같은 장이면 0.000 ms
        bounds = self.bounds = [int(round(n_od * k / chunks)) for k in range(chunks + 1)]
        q = queue.Queue(DECODE_QUEUE)
        caps = []
        for _ in range(chunks):
            c_, self.decode = _open_video(os.path.join(src, "rgb.mp4"))
            caps.append(c_)
        ex, inflight = ThreadPoolExecutor(COLOR_THREADS), collections.deque()   # inflight = 아직 안 끝난 장 (수를 묶어 메모리를 묶음 — 디코딩이 인코딩보다 빨라 원본 장이 쌓임: 2,000 장 × 8 MB)
        ths = [threading.Thread(target=self._decode_range, args=(caps[k], bounds[k], bounds[k + 1], k, q), name=f"stray-decode-{k}", daemon=True) for k in range(chunks)]
        left = chunks
        try:
            for th in ths:
                th.start()
            while left:
                try:
                    item = q.get(timeout=0.5)
                except queue.Empty:
                    if self._stop.is_set():                       # 구간이 오류로 멈춰(끝 표시를 못 넣었어도) 영원히 기다리지 않게
                        break
                    continue
                if item is None:
                    left -= 1
                    continue
                inflight.append(ex.submit(self._color_one, *item))
                while len(inflight) > 2 * COLOR_THREADS:          # 기다리는 장 수를 묶음 (줄 24장 + 풀 16장 ≈ 330 MB) — 끝난 장은 파일로 나감
                    inflight.popleft().result()
            while inflight:
                inflight.popleft().result()
            if self.dec["err"] is not None:
                raise self.dec["err"]
        except BaseException as e:                                # 풀 · 디코딩의 CaptureError 등 — finish · wait_color 가 다시 냄
            self._err = e
        finally:
            self._stop.set()                                      # 오류로 나갈 때 — 디코딩 스레드를 세우고 남은 일은 취소
            ex.shutdown(wait=True, cancel_futures=True)
            for th in ths:
                th.join()
            for c_ in caps:
                c_.release()
            self.frames_read = self.dec["i"]
            self.edge_ok = self._edge_check()
            self.landed = self.dec["landed"]
            if self.edge_ok is False and self._err is None:
                self._err = DecodeMisaligned(f"영상을 {self.chunks} 구간으로 나눠 읽은 경계 프레임이 차례로 읽은 것과 다름")
            with self._cv:
                self._color_finished = True
                self._cv.notify_all()

    def _edge_check(self):
        """구간 경계: 앞 구간이 마지막으로 꺼낸 장 = 뒤 구간이 찾아가 처음 꺼낸 장이어야 함 → True · False · 구간이 하나면 None"""
        if self.chunks <= 1:
            return None
        b, e = self.bounds, self.dec["edge"]
        pairs = [(e.get((k, b[k + 1] - 1)), e.get((k + 1, b[k + 1] - 1))) for k in range(self.chunks - 1)]
        return all(x is not None and y is not None and x.shape == y.shape and np.array_equal(x, y) for x, y in pairs)

    def wait_color(self, kid):
        """키프레임 kid 의 색 jpg 가 쓰일 때까지 기다림 (메쉬 단계가 장마다 부름). 색이 안 나오면 ColorMissing · 디코딩 오류면 그 오류"""
        with self._cv:
            while kid not in self._color_done and not self._color_finished:
                self._cv.wait(0.2)
            if kid in self._color_done:
                return
        if self._err is not None:
            raise self._err
        raise ColorMissing(f"키프레임 {kid} 의 색을 영상에서 꺼내지 못함 (영상 {self.frames_read}장 읽음) — 차례로 다시 돌릴 것")

    def abort(self):
        """뒤 스레드 · 프로세스를 세움 (부른 쪽이 차례로 다시 돌리기 전에)"""
        self._stop.set()
        if self._proc is not None and self._proc.is_alive():
            self._proc.terminate()
        if self._thread is not None:
            self._thread.join()

    @property
    def error(self):
        """색 꺼내기(디코딩 · 인코딩)에서 난 오류 — 없으면 None. wait_color · finish 가 다시 내는 것"""
        return self._err

    # ── 마무리 ─────────────────────────────────────────────────────
    def finish(self, strict=False):
        """색이 다 나오길 기다리고 stray_meta.json 을 씀 → 요약 dict. 색이 없는 키프레임: strict 면 ColorMissing, 아니면 그 장을 빼고 번호를 다시 매김 (차례로 돌 때와 같은 결과)"""
        log = self.log
        self.start_color()
        self._thread.join()
        if self._err is not None:
            raise self._err
        n = len(self.rows)
        missing = [kid for kid in range(1, n + 1) if kid not in self._color_done]
        if missing:
            if strict:
                raise ColorMissing(f"키프레임 {len(missing)}장의 색을 영상에서 꺼내지 못함 (첫 장 {missing[0]}, 영상 {self.frames_read}장 읽음) — 차례로 다시 돌릴 것")
            self._drop(missing)
            n = len(self.rows)
        edge_ok = self.edge_ok
        if self.chunks > 1:
            moved = {k: v for k, v in self.landed.items() if v[0] != v[1]}
            log(f"[stray] 영상을 {self.chunks} 구간으로 나눠 읽음" + (f" — 번호로 찾아간 자리가 앞에 선 구간 {len(moved)}개 (프레임이 빠진 영상): " +
                ", ".join(f"{w} → {j} ({w - j}장 앞)" for w, j in moved.values()) + " — 시각표로 바로잡음" if moved else ""))
        (W, H), (W0, H0), (DW, DH), (fx, fy, cx, cy) = self.size, self.size0, self.depth_size, self.intr
        rule, od, keep_full, shift, warns = self.rule, self.od, self.keep_full, self.shift, self.warns
        if keep_full:
            # kid 순서 → 그 full jpg 가 영상의 몇 번째 프레임인지 (키프레임 줄 - 1 · 첫 줄은 자기 줄 · 없으면 null). shift = 왜 -1 인지의 표시
            _write_text(os.path.join(self.kf, "full", "index.json"),
                        json.dumps(dict(rows=[self.full_rows.get(k) for k in range(1, n + 1)], shift=-1 if shift else 0, size=[W0, H0], quality=FULL_QUALITY)))
        conf_hist, conf_used = np.zeros(3), np.zeros(3)
        for hist, _, _ in self.stats:
            if hist is not None:
                conf_hist += hist[0]
                conf_used += hist[1]
        valid, used = [s[1] for s in self.stats], [s[2] for s in self.stats]
        P = np.array([r[1:4] for r in self.rows])
        fl = od[:, 9]
        t, step, speed, move_m, turn_deg, widen = self.t, self.step, self.speed, self.move_m, self.turn_deg, self.widen
        meta = dict(source=os.path.basename(os.path.normpath(self.src)), format="stray_scanner",
                    frames_total=int(len(od)), frames_read=int(self.frames_read), keyframes=n, dropped_fast=int(self.fast),
                    duration_s=round(float(t[-1] - t[0]), 1), path_length_m=round(float(step.sum()), 2),
                    extent_m=np.round(np.ptp(P, axis=0), 2).tolist(), camera_height_range_m=[round(float(P[:, 2].min()), 2), round(float(P[:, 2].max()), 2)],
                    speed_median_mps=round(float(np.median(speed)), 2), speed_max_mps=round(float(speed.max()), 2),
                    color_size=[W0, H0], depth_size_in=[DW, DH], keyframe_size=[W, H],
                    intrinsics=dict(fx=round(fx, 3), fy=round(fy, 3), cx=round(cx, 3), cy=round(cy, 3)),
                    focal_variation_pct=round(float(100 * np.ptp(fl) / np.median(fl)), 2),   # 프레임마다 초점거리가 조금 다름 — 한 값(camera_matrix.csv)으로 씀
                    confidence_pct=np.round(100 * conf_hist / max(conf_hist.sum(), 1), 1).tolist(),
                    confidence_used_pct=np.round(100 * conf_used / np.maximum(conf_hist, 1), 1).tolist(),   # 신뢰도 0 · 1 · 2 화소 중 맵에 쓴 비율
                    min_confidence=rule.get("min_confidence", 1),           # 예전 키 (가장 낮게 쓴 신뢰도) — 규칙은 depth_rule
                    depth_rule=rule, depth_pairing=self.pairing,            # 깊이 · 신뢰도 파일을 frame 번호로 짝지었나 (frame_ids)
                    valid_depth_pct=round(100 * float(np.mean(valid)), 1), used_depth_pct=round(100 * float(np.mean(used)), 1),
                    select=dict(move_m=move_m, turn_deg=turn_deg, max_speed_mps=self.max_speed, max_depth_m=self.max_depth_m, skip_s=self.skip_s,
                                max_keyframes=self.cap_n, widen=round(widen, 3), move_m_used=round(move_m * widen, 4), turn_deg_used=round(turn_deg * widen, 2)),
                    full_frames=dict(dir="keyframes/full", quality=FULL_QUALITY, size=[W0, H0], index="keyframes/full/index.json") if keep_full else None,   # 원래 크기 키프레임 (텍스처용) — index.json 의 rows[kid-1] = 영상 장 번호
                    video_decode=self.decode, color_shift=-1 if shift else 0, decode_chunks=self.chunks, decode_edge_same=edge_ok, decode_landed=self.landed,   # "hw" · "cpu" — 결과는 같음 · 키프레임 색 = 영상 프레임 i + color_shift · 나눠 읽기 구간 수 · 경계 확인
                    checks=dict(warnings=warns, info=self.info))            # validate 결과 — 주의는 보고서에 띄울 수 있게
        _write_text(os.path.join(self.out, "stray_meta.json"), json.dumps(meta, ensure_ascii=False, indent=1))   # 맨 끝 — 이 파일이 있으면 변환을 마친 것
        max_depth_m, near_conf1_m, floor_margin_m = self.max_depth_m, self.near_conf1_m, self.floor_margin_m
        rs = (f"신뢰도 {rule['min_confidence']} 이상 · {max_depth_m:g} m 안" if rule["name"] == "min" else
              f"신뢰도 2 는 {max_depth_m:g} m · 1 은 {near_conf1_m:g} m 안" + (f" · 바닥({rule['floor_z_m']} m) + {100 * floor_margin_m:g} cm 위만" if rule["name"] == "hf" else
                                                                             " (바닥 높이 조건 없음)" if rule["name"] == "dist" else " (신뢰도 그림 없음 — 모두)"))
        log(f"[stray] {meta['frames_total']}장 중 {meta['keyframes']}장 고름 (빨라서 뺀 것 {self.fast}) | 이동 {meta['path_length_m']} m · {meta['duration_s']} s | "
            f"깊이 규칙 {rule['name']}: {rs} | 쓸 수 있는 깊이 {meta['valid_depth_pct']}% 중 {meta['used_depth_pct']}% 씀 | 영상 디코딩 {self.decode}"
            f"{' · 원래 크기 키프레임 keyframes/full' if keep_full else ''} → {self.out}")
        return meta

    def _drop(self, missing):
        """색이 없는 키프레임을 빼고 번호를 다시 매김 (파일 이름 바꾸기 · 자세 다시 쓰기) — 차례로 돌 때 그 장이 빠진 것과 같은 결과"""
        gone = set(missing)
        kept = [k for k in range(1, len(self.rows) + 1) if k not in gone]
        for k in missing:
            for sub, ext in (("depth", "png"), ("calib", "yaml"), ("rgb", "jpg"), ("full", "jpg")):
                p = os.path.join(self.kf, sub, f"{k}.{ext}")
                if os.path.exists(p):
                    os.remove(p)
        (W, H), (fx, fy, cx, cy) = self.size, self.intr
        for new, old in enumerate(kept, 1):
            if new != old:                                          # new < old 라 겹치지 않음
                for sub, ext in (("depth", "png"), ("rgb", "jpg"), ("full", "jpg")):
                    p = os.path.join(self.kf, sub, f"{old}.{ext}")
                    if os.path.exists(p):
                        os.replace(p, os.path.join(self.kf, sub, f"{new}.{ext}"))
                os.remove(os.path.join(self.kf, "calib", f"{old}.yaml"))
                with open(os.path.join(self.kf, "calib", f"{new}.yaml"), "w", encoding="utf-8") as f:   # calib 안의 이름도 번호
                    f.write(CALIB.format(id=new, w=W, h=H, fx=fx, fy=fy, cx=cx, cy=cy))
        self.rows = [(*self.rows[old - 1][:8], new) for new, old in enumerate(kept, 1)]
        self.stats = [self.stats[old - 1] for old in kept]
        self.full_rows = {new: self.full_rows.get(old) for new, old in enumerate(kept, 1)}
        self.kid_of = {i: kept.index(k) + 1 for i, k in self.kid_of.items() if k not in gone}
        self._color_done = set(range(1, len(kept) + 1))
        self._write_trajectory()
        self.log(f"[stray] 색이 없는 키프레임 {len(missing)}장을 빼고 번호를 다시 매김 (영상 {self.frames_read}장 · 자세 {len(self.od)}줄)")


def _color_child(state, q):
    """색 프로세스 (Converter.start_color 가 spawn): 영상 디코딩 · 장마다 jpg 쓰기 — 끝난 장 번호를 q 로, 마지막에 ("end", 요약)"""
    cv = Converter.__new__(Converter)
    cv.__dict__.update(state)
    cv._cv, cv._color_done, cv._stop, cv._err, cv._thread, cv._proc = threading.Condition(), set(), threading.Event(), None, None, None
    cv.dec, cv.full_rows, cv._color_finished, cv._mq, cv.frames_read, cv.edge_ok, cv.chunks, cv.landed = dict(i=0, err=None, edge={}, skipped=[]), {}, False, q, 0, None, 1, {}
    try:
        cv._color_loop()
        err = None if cv._err is None else f"{cv._err}" if isinstance(cv._err, CaptureError) else f"{type(cv._err).__name__}: {cv._err}"
    except BaseException as e:                                     # 여기까지 오면 안 되지만 — 주 프로세스가 멈추지 않게
        err = f"{type(e).__name__}: {e}"
    q.put(("end", dict(frames_read=cv.frames_read, edge_ok=cv.edge_ok, full_rows=cv.full_rows, chunks=cv.chunks, decode=cv.decode, err=err,
                       misaligned=isinstance(cv._err, DecodeMisaligned), landed=cv.landed)))
    q.close()
    q.join_thread()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input")
    ap.add_argument("--out", required=True)
    ap.add_argument("--width", type=int, default=None, help="키프레임 가로 크기 (세로는 비율대로). 기본은 깊이 원래 크기(256×192). 사진 텍스처를 구울 때만 960 등으로")
    ap.add_argument("--conf-rule", default="hf", choices=CONF_RULES,
                    help="깊이 고르기: hf (기본 — 신뢰도 2 는 --max-depth 까지 · 1 은 3 m 안이고 바닥 + 10 cm 위만) · min (예전 — --min-conf 이상)")
    ap.add_argument("--min-conf", type=int, default=1, choices=[0, 1, 2], help="--conf-rule min 일 때: 이 신뢰도 밑의 깊이는 버림")
    ap.add_argument("--max-depth", type=float, default=5.0, help="이보다 먼 깊이는 버림 m (기본 5)")
    ap.add_argument("--move-m", type=float, default=0.05)
    ap.add_argument("--turn-deg", type=float, default=5.0)
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    try:
        src = find_capture(os.path.abspath(a.input), os.path.join(out, "_unzip"))
        if not src:
            sys.exit("Stray Scanner 촬영 폴더가 아님 (rgb.mp4 · odometry.csv · camera_matrix.csv · depth/ 가 있어야 함)")
        convert(src, out, a.width, a.min_conf, a.move_m, a.turn_deg, max_depth_m=a.max_depth, conf_rule=a.conf_rule)
    except CaptureError as e:
        sys.exit(f"[stray] 실패: {e}")


if __name__ == "__main__":
    main()
