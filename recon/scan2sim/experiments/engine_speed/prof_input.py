"""엔진 input 단계를 쪼개서 잼: zip 풀기 → validate → stray.convert(cProfile) → stray_mesh.build(cProfile). 엔진 코드는 안 고침.
python prof_input.py <촬영 zip> <작업 폴더>   → <작업 폴더>/times.json · convert_{cum,tot}.txt · build_{cum,tot}.txt
(다른 무거운 작업과 같이 돌리면 절대값이 부풀려짐 — 비율만 믿을 것)"""
import sys, os, time, cProfile, pstats, io, json, shutil
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))   # recon/
from scan2sim import stray, stray_mesh
ZIP = sys.argv[1]; W = sys.argv[2]; os.makedirs(W, exist_ok=True); T = {}

def top(pr, name, n=35):
    for key in ("cumulative", "tottime"):
        s = io.StringIO(); pstats.Stats(pr, stream=s).sort_stats(key).print_stats(n)
        open(os.path.join(W, f"{name}_{key[:3]}.txt"), "w", encoding="utf-8").write(s.getvalue())

t = time.time(); uz = os.path.join(W, "_unzip"); shutil.rmtree(uz, ignore_errors=True); src = stray.find_capture(ZIP, uz); T["unzip"] = round(time.time() - t, 1); print("unzip", T["unzip"], flush=True)
t = time.time(); errs, warns, info = stray.validate(src); T["validate"] = round(time.time() - t, 1); print("validate", T["validate"], flush=True)
mp = os.path.join(W, "input_map"); pr = cProfile.Profile(); t = time.time(); pr.enable(); sm = stray.convert(src, mp, log=lambda s: print(s, flush=True)); pr.disable(); T["convert"] = round(time.time() - t, 1); top(pr, "convert"); print("convert", T["convert"], flush=True)
bd = os.path.join(W, "build"); pr = cProfile.Profile(); t = time.time(); pr.enable(); m = stray_mesh.build(mp, bd, log=lambda s: print(s, flush=True), capture=src); pr.disable(); T["build"] = round(time.time() - t, 1); top(pr, "build"); print("build", T["build"], m.get("timing"), flush=True)
json.dump(T, open(os.path.join(W, "times.json"), "w")); print(json.dumps(T))
