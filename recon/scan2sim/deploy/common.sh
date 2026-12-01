# scan2sim 배포 스크립트들이 함께 쓰는 값 — 직접 실행하지 않고 다른 스크립트가 불러 씀.
# 바꾸고 싶으면 실행할 때 환경 변수로 줌. 예: S2S_PORT=8010 bash start.sh
# 켤 때마다 같은 값을 쓰려면 ~/scan2sim_run/settings.env 에 "S2S_이름=값" 줄로 적어 둠 — 실행할 때 따로 주지 않은 값은 거기서 읽음.
#   예(시연 전까지 결과를 지우지 않기):  S2S_TTL_HOURS=0  /  S2S_KEEP=-1

DEPLOY_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RECON_DIR="$(cd "$DEPLOY_DIR/../.." && pwd)"                 # <레포>/recon

S2S_RUN="${S2S_RUN:-$HOME/scan2sim_run}"                      # 로그 · 프로세스 번호 · 접속 코드 · settings.env
S2S_FROM_FILE=""                                              # settings.env 에서 읽은 것 (start.sh 가 보여 줌)
if [ -f "$S2S_RUN/settings.env" ]; then
    while IFS='=' read -r _k _v; do
        case "$_k" in
            S2S_CODE|S2S_RUN|S2S_CRONTAB) ;;                      # 코드는 code 파일에, 이 폴더 자신은 여기서 못 바꿈
            *) if [ -z "${!_k+x}" ]; then export "$_k=$_v"; S2S_FROM_FILE+="$_k=$_v "; fi ;;
        esac
    done < <(grep -E '^S2S_[A-Z_]+=[^[:space:]]*$' "$S2S_RUN/settings.env")
    unset _k _v
fi
S2S_ENV="${S2S_ENV:-$HOME/scan2sim_env}"                      # 파이썬 가상 환경
S2S_JOBS="${S2S_JOBS:-$HOME/scan2sim_jobs}"                   # 올린 파일과 결과 (레포 밖)
S2S_BIN="${S2S_BIN:-$HOME/.local/bin}"                        # cloudflared 를 두는 곳
S2S_PORT="${S2S_PORT:-8000}"
S2S_TUNNEL="${S2S_TUNNEL:-1}"                                 # 0 이면 터널 없이 이 컴퓨터에서만
S2S_SAMPLES="${S2S_SAMPLES:-$HOME/scan2sim_samples}"          # 예시 파일(.zip · .glb) 폴더 — 있을 때만 서버에 넘김
S2S_MIN_FREE_GB="${S2S_MIN_FREE_GB:-20}"                      # 디스크 여유가 이보다 적으면 새 작업을 거절(507)
S2S_QR="${S2S_QR:-1}"                                         # 0 이면 status.sh 가 QR 을 그리지 않음
# 줄 때만 서버에 넘기는 것(안 주면 서버 기본값): S2S_TIMEOUT_MIN(20) · S2S_MAX_WAIT(5) · S2S_TTL_HOURS(24) · S2S_KEEP(5) · S2S_CODE_TRIES(30)

PY="$S2S_ENV/bin/python"
CLOUDFLARED="$S2S_BIN/cloudflared"
command -v cloudflared >/dev/null 2>&1 && [ ! -x "$CLOUDFLARED" ] && CLOUDFLARED="$(command -v cloudflared)"

say()  { printf '%s\n' "$*"; }
fail() { printf '실패: %s\n' "$*" >&2; exit 1; }

# 프로세스 번호 파일에 적힌 프로세스 묶음이 살아 있는가
alive() { [ -f "$1" ] && kill -0 "$(cat "$1")" 2>/dev/null; }

# 작업 폴더가 있는 디스크의 여유 (GB, 내림)
free_gb() { echo $(( $(df -Pk "$S2S_JOBS" | awk 'NR==2 {print $4}') / 1048576 )); }

# 터널 로그에서 지금 터널의 주소 — 마지막으로 "터널 켬" 한 뒤에 나온 것만 (다시 켜진 뒤 새 주소가 나오기 전에 예전 주소를 보여 주지 않게)
tunnel_url() {
    awk '/터널 켬/ { u = "" }
         match($0, /https:\/\/[a-z0-9-]+\.trycloudflare\.com/) { s = substr($0, RSTART, RLENGTH); if (s != "https://api.trycloudflare.com") u = s }
         END { if (u != "") print u }' "$S2S_RUN/tunnel.log" 2>/dev/null
}

# 터널 주소가 실제로 열리는가 — 이 컴퓨터에서 그 주소로 첫 화면을 받아 봄 (cloudflared 가 살아 있어도 Cloudflare 쪽에서 터널이 없어질 수 있음, 11.30)
# $1 주소 · $2 몇 번까지 해 볼지(3초 간격 — 방금 켠 주소는 이름이 퍼지는 데 몇 초 걸림)
tunnel_open() {
    "$PY" - "$1" "${2:-1}" <<'EOF' 2>/dev/null
import sys, time, urllib.request
for i in range(int(sys.argv[2])):
    try:
        r = urllib.request.Request(sys.argv[1] + "/", headers={"User-Agent": "scan2sim-check"})      # 기본 값(Python-urllib)은 Cloudflare 가 막을 수 있음
        if urllib.request.urlopen(r, timeout=8).status == 200:
            sys.exit(0)
    except Exception:
        pass
    if i + 1 < int(sys.argv[2]):
        time.sleep(3)
sys.exit(1)
EOF
}
