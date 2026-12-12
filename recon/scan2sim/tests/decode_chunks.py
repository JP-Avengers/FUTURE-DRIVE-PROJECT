"""영상을 나눠 읽기(S2S_DECODE_CHUNKS) — 차례로 읽은 것과 키프레임 색 · 번호 · 자세 · 요약이 바이트까지 같은지, 자리가 어긋나면 차례로 다시 읽는지 (가상 촬영본, 서버 없이).

    cd recon
    python -m scan2sim.tests.decode_chunks <촬영 zip · 폴더> [--work <폴더>] [--json 결과.json]

검사
  시각표    stray._video_table (mp4 의 stts · ctts) 이 OpenCV 가 차례로 grab 하며 주는 POS_MSEC 과 같은지 (장 수 · 0.5 ms 안)
  같음      차례로(구간 1) vs 나눠 읽기(구간 4, 짧은 영상도 나누게 DECODE_MIN_FRAMES 를 0 으로) — keyframes/rgb · full · depth · calib 파일 해시 ·
            trajectory · stray_meta.json (decode_* 빼고) 이 같음. 나눈 쪽은 실제로 decode_chunks 4 · decode_edge_same true 였는지도 봄
  어긋남    시각표를 일부러 반 지점부터 한 장 밀어 주면(DecodeMisaligned) convert 가 차례로 다시 읽어 같은 결과를 내는지 — 색을 같은 프로세스의
            스레드로 꺼내게 해서(S2S_COLOR_PROC=0) 바꿔 끼운 시각표가 먹게 함
  엔진      python -m scan2sim 으로 끝까지 (구간 4) — input_map 의 키프레임 파일이 차례로 읽은 것과 같음
종료 코드: 0 = 통과 · 1 = 실패
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np

from scan2sim import stray

RECON = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SKIP_META = ("decode_chunks", "decode_edge_same", "decode_landed", "video_decode")


def digest(mp):
    """맵 폴더의 키프레임 파일 · 자세 · 요약 해시 (decode_* 는 뺌)"""
    h = {}
    for sub in ("rgb", "full", "depth", "calib"):
        d = os.path.join(mp, "keyframes", sub)
        if os.path.isdir(d):
            for f in sorted(os.listdir(d)):
                with open(os.path.join(d, f), "rb") as fh:
                    h[f"{sub}/{f}"] = hashlib.md5(fh.read()).hexdigest()
    with open(os.path.join(mp, "trajectory_camera_optical.txt"), "rb") as fh:
        h["trajectory"] = hashlib.md5(fh.read()).hexdigest()
    m = json.load(open(os.path.join(mp, "stray_meta.json"), encoding="utf-8"))
    for k in SKIP_META:
        m.pop(k, None)
    h["stray_meta"] = hashlib.md5(json.dumps(m, sort_keys=True).encode()).hexdigest()
    return h


def differ(a, b):
    return [k for k in sorted(set(a) | set(b)) if a.get(k) != b.get(k)]


def convert(src, out, chunks, logs, color_proc=True):
    """stray.convert 를 구간 수를 바꿔 — 모듈 값(이 프로세스의 스레드)과 환경 변수(색을 꺼내는 자식 프로세스는 가져올 때 환경에서 읽음) 둘 다"""
    shutil.rmtree(out, ignore_errors=True)
    env = dict(S2S_DECODE_CHUNKS=str(chunks), S2S_DECODE_MIN_FRAMES="0", S2S_COLOR_PROC="1" if color_proc else "0")
    keep = stray.DECODE_CHUNKS, stray.DECODE_MIN_FRAMES, {k: os.environ.get(k) for k in env}
    stray.DECODE_CHUNKS, stray.DECODE_MIN_FRAMES = chunks, 0
    os.environ.update(env)
    try:
        stray.convert(src, out, log=logs.append)
    finally:
        stray.DECODE_CHUNKS, stray.DECODE_MIN_FRAMES = keep[0], keep[1]
        for k, v in keep[2].items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
    return json.load(open(os.path.join(out, "stray_meta.json"), encoding="utf-8"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input")
    ap.add_argument("--work")
    ap.add_argument("--json")
    a = ap.parse_args()
    work = a.work or tempfile.mkdtemp(prefix="s2s_chunks_")
    os.makedirs(work, exist_ok=True)
    res, fails = {}, []

    def check(name, ok, info=""):
        res[name] = dict(ok=bool(ok), info=info)
        print(f"  {'통과' if ok else '실패'}  {name}" + (f" — {info}" if info else ""))
        if not ok:
            fails.append(name)

    src = stray.find_capture(os.path.abspath(a.input), os.path.join(work, "_unzip"))
    if not src:
        print("Stray 촬영본이 아님"); sys.exit(1)

    # 1. 시각표 = OpenCV 가 차례로 준 시각
    import cv2
    table = stray._video_table(os.path.join(src, "rgb.mp4"))
    cap = cv2.VideoCapture(os.path.join(src, "rgb.mp4"))
    pos = []
    while cap.grab():
        pos.append(cap.get(cv2.CAP_PROP_POS_MSEC))
    cap.release()
    n = min(len(pos), len(table) if table is not None else 0)
    gap = float(np.abs(np.array(pos[:n]) - table[:n]).max()) if n else float("inf")
    check("시각표", table is not None and abs(len(table) - len(pos)) <= 1 and gap <= 0.5,
          f"표 {len(table) if table is not None else None}장 · OpenCV {len(pos)}장 · 차이 최대 {gap:.3f} ms")

    # 2. 차례로 vs 나눠 읽기
    logs = []
    m1 = convert(src, os.path.join(work, "seq"), 1, logs)
    m4 = convert(src, os.path.join(work, "chunk4"), 4, logs)
    d = differ(digest(os.path.join(work, "seq")), digest(os.path.join(work, "chunk4")))
    check("나눠 읽기 = 차례로", not d and m4.get("decode_chunks") == 4 and m4.get("decode_edge_same") is True and m1.get("decode_chunks") == 1,
          f"다른 파일 {len(d)}개{(' ' + str(d[:4])) if d else ''} · 구간 {m4.get('decode_chunks')} · 경계 같음 {m4.get('decode_edge_same')} · 키프레임 {m4.get('keyframes')}장")

    # 3. 시각표가 틀리면 차례로 다시 (같은 프로세스 스레드로 — 바꿔 끼운 표가 먹게)
    real = stray._video_table

    def bent(path):
        t = real(path).copy()
        t[len(t) // 2:] += float(np.median(np.diff(t)))
        return t
    stray._video_table = bent
    logs = []
    try:
        m = convert(src, os.path.join(work, "misaligned"), 4, logs, color_proc=False)
    finally:
        stray._video_table = real
    d = differ(digest(os.path.join(work, "seq")), digest(os.path.join(work, "misaligned")))
    retried = any("차례로 다시" in s for s in logs)
    check("어긋나면 차례로 다시", not d and retried and m.get("decode_chunks") == 1, f"다시 읽음 {retried} · 구간 {m.get('decode_chunks')} · 다른 파일 {len(d)}개")

    # 4. 엔진 끝까지 (구간 4)
    out = os.path.join(work, "engine")
    shutil.rmtree(out, ignore_errors=True)
    env = dict(os.environ, S2S_DECODE_CHUNKS="4", S2S_DECODE_MIN_FRAMES="0", PYTHONIOENCODING="utf-8")
    p = subprocess.run([sys.executable, "-m", "scan2sim", src, "--out", out], cwd=RECON, capture_output=True, text=True, encoding="utf-8", errors="replace", env=env)
    mp = os.path.join(out, "input_map")
    d = differ(digest(os.path.join(work, "seq")), digest(mp)) if os.path.exists(os.path.join(mp, "stray_meta.json")) else ["(stray_meta 없음)"]
    me = json.load(open(os.path.join(mp, "stray_meta.json"), encoding="utf-8")) if not d or d[0] != "(stray_meta 없음)" else {}
    check("엔진 끝까지 (구간 4)", p.returncode == 0 and not d and me.get("decode_chunks") == 4,
          f"종료 {p.returncode} · 구간 {me.get('decode_chunks')} · 다른 파일 {len(d)}개" + (f" · {p.stdout[-300:]}" if p.returncode else ""))

    if a.json:
        json.dump(dict(ok=not fails, checks=res), open(a.json, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    if not a.work:
        shutil.rmtree(work, ignore_errors=True)
    print("decode_chunks:", "통과" if not fails else f"실패 {fails}")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
