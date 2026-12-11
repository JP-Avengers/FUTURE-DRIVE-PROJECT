"""같이 돌리기 시험 — 서버를 --parallel 2 로 띄우고 예시 파일(가상의 방 GLB) 두 건을 바로 줄에 넣어, 둘이 **같이** 돌고(health 의 running_count 가 2) 둘 다 끝까지 가는지 본다.

    cd recon
    python -m scan2sim.tests.parallel <방.glb> [--json 결과.json]

끝 줄: PARALLEL_OK · PARALLEL_FAIL. 서버는 새로 띄우고 끝나면 끈다 (작업 폴더는 임시 폴더). 두 건 모두 엔진이 따로 도는 프로세스라 결과는 혼자 돌릴 때와 같다
(같은 입력 두 번은 tests/repeat 가 봄) — 여기서는 상태 · 판정만 본다."""
import argparse
import json
import os
import secrets
import shutil
import sys
import tempfile
import time

from .e2e import OK, Broken, Checks, start_server, stop_server, wait


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("glb")
    ap.add_argument("--json")
    ap.add_argument("--timeout", type=int, default=600)
    a = ap.parse_args()
    if not os.path.isfile(a.glb):
        print(f"parallel: 파일이 없음 — {a.glb}", flush=True)
        sys.exit(2)
    C, srv, rc, t0 = Checks(), None, None, time.time()
    tmp = tempfile.mkdtemp(prefix="scan2sim_par_")
    out = dict(input=os.path.abspath(a.glb))
    try:
        sd = os.path.join(tmp, "samples")
        os.makedirs(sd)
        for nm in ("a.glb", "b.glb"):
            shutil.copyfile(a.glb, os.path.join(sd, nm))
        log = open(os.path.join(tmp, "server.txt"), "w", encoding="utf-8")
        srv, api = start_server(os.path.join(tmp, "jobs"), secrets.token_hex(4), log, extra=["--parallel", "2", "--samples", sd])
        if not srv:
            raise Broken(f"서버가 뜨지 않음 — {tmp}/server.txt")
        st, h = api.call("GET", "/api/health")
        C.add("health 에 parallel 2", st == 200 and h.get("parallel") == 2 and h.get("running_count") == 0, f"HTTP {st} {h}")
        jids = []
        for nm in ("a.glb", "b.glb"):
            st, r = api.call("POST", f"/api/samples/{nm}/jobs")
            if st != 200:
                raise Broken(f"예시 파일 작업 만들기 HTTP {st} {r}")
            jids.append(r["id"])
        peak, t1 = 0, time.time()
        while time.time() - t1 < 60:                             # 두 번째 건이 줄에서 기다리지 않고 바로 도는지 — 첫 60 초 안에 running_count 2 를 봐야 함
            st, h = api.call("GET", "/api/health")
            peak = max(peak, int(h.get("running_count") or 0))
            if peak >= 2:
                break
            time.sleep(0.5)
        C.add("두 건이 같이 돎 (running_count 2)", peak == 2, f"가장 많을 때 {peak}건")
        jobs = [wait(api, j, a.timeout) for j in jids]
        for nm, j in zip(("a", "b"), jobs):
            C.add(f"{nm}: done · 판정 {OK}", j["status"] == "done" and j.get("verdict") in OK, f"{j['status']} · {j.get('verdict')} · {j['_seconds']}초" + (f" · {j.get('error')}" if j.get("error") else ""))
        st, h = api.call("GET", "/api/health")
        C.add("끝난 뒤 running_count 0 · queue_length 0", h.get("running_count") == 0 and h.get("queue_length") == 0 and h.get("running") is False, str(h))
        out.update(jobs=[dict(id=j["id"], status=j["status"], verdict=j.get("verdict"), seconds=j["_seconds"]) for j in jobs], peak_running=peak)
    except Broken as e:
        print(f"  중단 — {e}", flush=True)
        out["broken"], rc = str(e), 2
    finally:
        if srv:
            stop_server(srv)
        shutil.rmtree(tmp, ignore_errors=True)
        out.update(ok=C.ok and rc is None, checks=C.rows, total_s=round(time.time() - t0, 1))
        if a.json:
            json.dump(out, open(a.json, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"PARALLEL_{'OK' if out['ok'] else 'FAIL'} — 검사 {sum(r['ok'] for r in C.rows)}/{len(C.rows)} · {out['total_s']}초", flush=True)
    sys.exit(rc if rc is not None else (0 if out["ok"] else 1))


if __name__ == "__main__":
    main()
