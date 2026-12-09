#!/usr/bin/env bash
# 서버(ThinkPad)에서 한 번 돌려 결과를 붙여 주면 됨: GPU · 디코더 · CPU · 램 · 디스크, 그리고 영상 디코딩 속도(CPU vs 하드웨어).
#   bash server_check.sh [rgb.mp4] [촬영본.zip]   (영상을 주면 3000 프레임 디코딩 시간을, zip 을 주면 풀기 시간(스레드 1 · 8 · 32)을 잼)
set -u
echo "== CPU";     lscpu | grep -E "Model name|^CPU\(s\)|Thread|MHz" | head -4
echo "== 램";      free -h | head -2
echo "== 디스크";  df -h ~ | tail -1
echo "== GPU";     (nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv 2>/dev/null || echo "nvidia-smi 없음 — 드라이버 안 깔림?")
echo "== ffmpeg";  (ffmpeg -hide_banner -hwaccels 2>/dev/null | tr '\n' ' '; echo) || echo "ffmpeg 바이너리 없음"
echo "== 파이썬 OpenCV 의 FFmpeg"
PY="${PY:-python3}"
"$PY" - "${1:-}" <<'EOF'
import sys, time, cv2
b = cv2.getBuildInformation(); i = b.find("Video I/O"); print(b[i:i + 320].replace("\n", " | "))
v = sys.argv[1]
if v:
    for name, args in (("CPU", []), ("HW(any)", [cv2.CAP_PROP_HW_ACCELERATION, cv2.VIDEO_ACCELERATION_ANY])):
        cap = cv2.VideoCapture(v, cv2.CAP_FFMPEG, args); t = time.time(); n = 0
        while n < 3000 and cap.grab(): n += 1
        print(f"{name}: {n}장 {time.time() - t:.1f} s = {n / (time.time() - t):.0f} fps · 하드웨어 {cap.get(cv2.CAP_PROP_HW_ACCELERATION)} (0 = 안 됨)")
EOF
if [ -n "${2:-}" ]; then
  echo "== zip 풀기 (스레드 수별, $2)"
  export PYTHONPATH="$(cd "$(dirname "$0")/../../.." && pwd)"        # recon/ — scan2sim 을 import 하려고
  for n in 1 8 32; do
    rm -rf /tmp/s2s_unzip_test; mkdir -p /tmp/s2s_unzip_test
    S2S_UNZIP_THREADS=$n "$PY" - "$2" <<'EOF2'
import sys, os, time
from scan2sim import stray
t = time.time(); stray.find_capture(sys.argv[1], "/tmp/s2s_unzip_test"); print(f"  스레드 {os.environ['S2S_UNZIP_THREADS']}: {time.time() - t:.1f} s")
EOF2
  done
  rm -rf /tmp/s2s_unzip_test
fi
