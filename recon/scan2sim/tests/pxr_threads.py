"""pxr(usd-core)를 여러 스레드가 처음 같이 불러와도 엔진이 깨지지 않는지 (엔진 없이, 몇 초).

    cd recon && python -m scan2sim.tests.pxr_threads [--runs 10]

까닭 (12/19, D 서버 시험 묶음의 patch_only 실패): usd-core 26.8 은 두 스레드가 pxr 를 **처음** 같이 import 하면
한쪽이 덜 만들어진 모듈을 받음 — `module 'pxr.Usd' has no attribute 'Stage'` 또는
`'NoneType' object has no attribute '__MFB_FULL_PACKAGE_NAME'`. 엔진에서는 core.preload 의 뒤 스레드 ·
미리 만드는 화면용 GLB 스레드 · 주 스레드의 진단이 겹칠 때 남 (리눅스 서버 4/6, 이 PC 는 시각이 달라 운 좋게 통과).
고친 것: core.run 이 단계를 돌리기 전에 주 스레드에서 pxr 를 먼저 불러옴 (core.load_usd_first, 0.1 s 안팎).

시험: 새 프로세스마다 core.run 에 가짜 단계 하나를 줌 — 단계 안에서 뒤 스레드가 화면용 GLB 와 같은 줄로,
주 스레드가 진단(check_floor_layers)과 같은 줄로 pxr 를 같이 불러옴. --runs 번 모두 Usd.Stage 가 있고 예외가 없어야 통과.
(고치기 전 코드에서는 리눅스 · Windows 둘 다 대부분 깨짐 — 고친 뒤 0 이어야 함)
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile

CHILD = r"""
import sys, threading
from scan2sim.core import Context, run, PASS, Result

def stage(ctx):
    err = []
    def bg():
        try:
            from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdShade      # preview.write 와 같은 줄
        except Exception as e:
            err.append(f"뒤 스레드 {type(e).__name__}: {e}")
    t = threading.Thread(target=bg)
    t.start()
    try:
        from pxr import Usd, UsdGeom                                     # tools/check_floor_layers 와 같은 줄
        if not hasattr(Usd, "Stage"):
            err.append("주 스레드: pxr.Usd 에 Stage 없음 (덜 만들어진 모듈)")
    except Exception as e:
        err.append(f"주 스레드 {type(e).__name__}: {e}")
    t.join()
    return Result(PASS, " · ".join(err) or "ok")

res = run([("pxr", stage)], Context(out=sys.argv[1]))
print("RESULT", res[0]["summary"])
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--json")
    a = ap.parse_args()
    recon = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONPATH=recon + os.pathsep + os.environ.get("PYTHONPATH", ""))
    bad = []
    with tempfile.TemporaryDirectory() as tmp:
        for k in range(a.runs):
            try:                                                # 같이 불러오다 서로 기다리며 멈추기도 함 — 멈춤도 실패
                p = subprocess.run([sys.executable, "-c", CHILD, os.path.join(tmp, str(k))], capture_output=True, text=True, encoding="utf-8", errors="replace",
                                   env=env, cwd=recon, timeout=60)
            except subprocess.TimeoutExpired:
                bad.append("60 초 안에 끝나지 않음 (불러오다 멈춤)")
                continue
            line = next((ln for ln in p.stdout.splitlines() if ln.startswith("RESULT ")), None)
            got = line[7:] if line else f"종료 코드 {p.returncode} · {(p.stderr.strip().splitlines() or ['출력 없음'])[-1]}"
            if got != "ok":
                bad.append(got)
    ok = not bad
    print(f"  {'통과' if ok else '실패'}  pxr 를 두 스레드가 처음 같이 불러와도 깨지지 않음 — {a.runs - len(bad)}/{a.runs} 번 정상"
          + (f" · 예: {bad[0]}" if bad else ""))
    if a.json:
        json.dump(dict(ok=ok, runs=a.runs, bad=bad), open(a.json, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("PXR_THREADS_OK" if ok else "PXR_THREADS_FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
