"""엔진 결과(작업 폴더) 하나에 화질 단계를 처음부터 끝까지 차례로 돌림.
python run_all.py <작업> <출력 폴더> [--base=<이미 있는 vt 출력>] [--shift=-2]
차례: 사람 구간 찾기(people_frames) → 바닥 사진 맞추기(pose_photo — 실패하면 건너뜀, --no-floor-align 으로 끔) → 배경막 · 평면 판 · 모서리 · 기둥 면(vt_corners) → 평평한 조각 세기(census ×2) → 판(vt_panels)
      → 곧은 기둥(vt_posts) → 상자(vt_boxes) → 책장(vt_shelves) → 책상 윗판(vt_desks) → 의자(vt_chairs)
 --base 를 주면 판까지(앞의 넷)는 건너뛰고 그 출력에서 시작 (판 후보 찾기가 흔들려서, 확인해 둔 판을 그대로 쓰고 싶을 때).
 --shift 는 사진을 몇 프레임 당겨 쓸지 (one_frame/RESULT.md, 기본은 당기지 않음).
결과: <출력 폴더>/final (마지막 단계의 출력) · summary.json (단계마다 걸린 시간 · 바꾼 개수) · <단계>.log. 엔진 파일은 건드리지 않음."""
import sys, os, json, subprocess, time
here = os.path.dirname(os.path.abspath(__file__))
opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)
job, out = [a for a in sys.argv[1:] if not a.startswith("--")][:2]
os.makedirs(out, exist_ok=True)
env = dict(os.environ, PYTHONUTF8="1")
# S2S_FLAT_ZONES(가구가 가린 벽 · 바닥도 평평한 판으로)는 기본으로 켜지 않는다: 덮는 넓이는 늘지만(강의실 바닥 39 → 72 %) 가구 근처의 타일 줄이 흐려져 사용자가 "아까 것이 낫다"고 함 (README)
env.setdefault("S2S_LOCAL_PLANES", "2")        # 벽을 조각마다 따로(방향도 4도까지 맞춰) 평면으로 잡음 — 복도 벽 판 83 → 161 m², 연구실은 그대로 (README)
if opt("shift", ""): env["S2S_FRAME_SHIFT"] = opt("shift", "")
summ = dict(job=job, steps=[])
B = lambda n: os.path.join(here, "boards", n)
D = lambda n: os.path.join(out, n)

def run(name, args):
    t0 = time.time()
    r = subprocess.run([sys.executable] + args, env=env, capture_output=True, text=True, encoding="utf-8", errors="replace")
    with open(D(name + ".log"), "w", encoding="utf-8") as f:
        f.write(r.stdout); f.write(os.linesep + "--- stderr ---" + os.linesep); f.write(r.stderr)
    summ["steps"].append(dict(step=name, seconds=round(time.time() - t0, 1), ok=r.returncode == 0))
    json.dump(summ, open(D("summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"{name}: {'끝' if r.returncode == 0 else '실패'} {time.time() - t0:.0f}초", flush=True)
    if r.returncode != 0:
        print(r.stderr[-1500:]); sys.exit(1)

run("0_people", [B("people_frames.py"), job, D("people.json")])
people = json.load(open(D("people.json"), encoding="utf-8"))["arg"]
summ["people"] = people
P = [] if people == "0-0" else [f"--people={people}"]
# 바닥 사진 맞추기: 바닥에 사진을 펼 때만 쓸 카메라 자세를 바닥 사진끼리의 어긋남으로 풂 (pose_photo/, README). 깊이 · 메쉬 · 다른 판은 원래 자세 그대로.
# 바닥 사진 쌍이 모자라는 촬영에서는 실패할 수 있다 → 실패하면 맞추지 않고 그대로 간다.
if "--no-floor-align" not in sys.argv:
    t0 = time.time(); fw = D("floor_work"); os.makedirs(fw, exist_ok=True); e2 = dict(env, S2S_LAB_JOB=job, POSE_PHOTO_WORK=fw); PP = lambda n: os.path.join(here, "pose_photo", n); okf = True
    for args in ([PP("prep.py")], [PP("measure.py"), os.path.join(fw, "m_base.pkl")], [PP("solve.py"), os.path.join(fw, "m_base.pkl"), os.path.join(fw, "floor_poses.npy"), "--sig_step_cm", "0.3"]):
        r = subprocess.run([sys.executable] + args, env=e2, cwd=os.path.join(here, "pose_photo"), capture_output=True, text=True, encoding="utf-8", errors="replace")
        with open(D("0b_floor_align.log"), "a", encoding="utf-8") as f: f.write(r.stdout); f.write(r.stderr)
        if r.returncode != 0: okf = False; break
    okf = okf and os.path.exists(os.path.join(fw, "floor_poses.npy")); summ["steps"].append(dict(step="0b_floor_align", seconds=round(time.time() - t0, 1), ok=okf)); print(f"0b_floor_align: {'끝' if okf else '건너뜀(실패)'} {time.time() - t0:.0f}초", flush=True)
    if okf: env["S2S_FLOOR_POSES"] = os.path.join(fw, "floor_poses.npy")
base = opt("base", "")
if not base:
    run("1_corners", [B("vt_corners.py"), job, D("1_corners"), "--occl", "--box"])
    run("2_census_small", [B("census.py"), job, D("1_corners"), "--min-area=0.12", "--name=census_small.json"])
    run("2_census_horiz", [B("census.py"), job, D("1_corners"), "--horiz"])
    run("3_panels", [B("vt_panels.py"), job, D("1_corners"), D("3_panels")])
    base = D("3_panels")
run("4_posts", [B("vt_posts.py"), job, base, D("4_posts")])
run("5_boxes", [B("vt_boxes.py"), job, D("4_posts"), D("5_boxes")] + P)
run("6_shelves", [B("vt_shelves.py"), job, D("5_boxes"), D("6_shelves")] + P)
run("7_desks", [B("vt_desks.py"), job, D("6_shelves"), D("7_desks")] + P)
run("8_chairs", [B("vt_chairs.py"), job, D("7_desks"), D("final")] + P)
# 파편 지우기(vt_debris) · 작은 구멍 메우기(vt_holes) · 평면에 붙이기(vt_snap)는 넣지 않는다: 사용자가 연구실을 3D 로 보고 셋 다 "아까 것(이 단계들 없는 것)이 낫다"고 함 (README)
r = json.load(open(os.path.join(D("final"), "result.json"), encoding="utf-8"))
summ["result"] = dict(sheets=len(r["sheets"]), posts=len(r.get("posts", [])), boxes=len(r.get("boxes", [])), shelves=[(s_["uprights"], s_["shelves"]) for s_ in r.get("shelves", [])],
                      desks=len(r.get("desks", [])), chairs=len(r.get("chairs", [])), total_s=round(sum(s_["seconds"] for s_ in summ["steps"]), 1))
json.dump(summ, open(D("summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
print(json.dumps(summ["result"], ensure_ascii=False))
