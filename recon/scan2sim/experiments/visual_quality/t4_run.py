"""T4(가구만 texrecon) 한 번에 · 빠르게: 메쉬 만들기와 사진 고르기를 동시에 → texrecon(WSL, 리눅스 디스크에 씀) → 결과 옮기기 → GLB.
python t4_run.py <작업> <vt 출력(바탕 ①)> <작업 폴더> <새 vt 출력> [--glb=<결과.glb>] [--views=<이미 만든 views_n 폴더>] [--full=<input_map/keyframes/full>] [--every=3] [--plane-dist=0.06]
  --full: 엔진이 남긴 원래 크기 키프레임 — 영상을 다시 풀지 않음 (fast_views.py --full)
texrecon_run.py 의 T4 와 같은 결과를 내되 낭비를 뺌:
- texrecon 에는 칠할 면(가구 = 원래 메쉬 중 판에 안 덮이고 벽 · 천장 · 바닥 평면 PD 옆이 아닌 면)만 + 가림 판단용 판(원래의 큰 삼각형 — 사진 한 장에 다 안 들어와 칠해지지 않음, 가리기만 함)
  (예전: 면 107 만 개를 다 칠하고 64 만 개 중 20 만 개만 썼다.)
- 사진 고르기 · 노출 맞추기는 메쉬를 만드는 동안 따로 돈다(fast_views.py).
- texrecon 은 WSL 의 리눅스 디스크에 쓴다(Windows 폴더에 쓰면 4.5 분 중 1.7 분이 저장)."""
import sys, os, glob, json, time, shutil, subprocess
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "leg_votes"))
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); PY = sys.executable

def wall_mask(Q, out, PD):
    """원래 메쉬 면(F,3,3) 중 벽 · 천장 · 바닥 · 화이트보드 판의 평면 PD 옆(같은 쪽을 봄)인 면 — 바탕 색 그대로 둘 면. texrecon_run.py load --keep-sheets 와 같은 규칙"""
    qc = Q.mean(1); qn = np.cross(Q[:, 1] - Q[:, 0], Q[:, 2] - Q[:, 0]); qn /= np.linalg.norm(qn, axis=1, keepdims=True) + 1e-12; wall = np.zeros(len(qc), bool)
    for p in sorted(glob.glob(os.path.join(out, "sheet_*.npz"))):
        v0 = np.load(p)["v"].astype(np.float64)
        if len(v0) < 3: continue
        c0 = v0.mean(0); _, sg, Vt = np.linalg.svd(v0 - c0, full_matrices=False)
        if sg[2] / np.sqrt(len(v0)) > 0.003 or sg[1] / np.sqrt(len(v0)) < 0.2: continue       # 평평하고 넓은 판만
        n0 = Vt[2]; wall |= (np.abs((qc - c0) @ n0) < PD) & (np.abs(qn @ n0) > 0.85)
    return wall

def build_mesh(job, out, d, PD):
    import texrecon_run as tr
    V, F, drop = tr.base(job, out); keep = np.nonzero(~drop)[0]; Q = V[F[keep]].astype(np.float64); wall = wall_mask(Q, out, PD); fur = keep[~wall]
    used = np.unique(F[fur]); rm = np.full(len(V), -1); rm[used] = np.arange(len(used)); Vs, Fs = [V[used]], [rm[F[fur]]]; nv = len(used); occ = 0
    for p in sorted(glob.glob(os.path.join(out, "sheet_*.npz"))):                              # 가림 판단용 판: 면이 작은 판(조명처럼 잘게 짠 것)은 칠해질 수 있어 뺌 — 천장의 조명은 가구를 가리지 않음
        s = np.load(p); v, f = s["v"], s["f"]
        if not len(f): continue
        e = np.linalg.norm(v[f] - v[np.roll(f, -1, 1)], axis=2).max(1)
        if np.median(e) < 0.3: continue
        Vs.append(v); Fs.append(f + nv); nv += len(v); occ += len(f)
    tr.write_ply(os.path.join(d, "mesh_t4.ply"), np.vstack(Vs), np.vstack(Fs)); np.save(os.path.join(d, "fur_face.npy"), fur)
    return dict(furniture_faces=int(len(fur)), wall_faces=int(wall.sum()), occluder_faces=int(occ))

def wsl(path):
    p = os.path.abspath(path).replace("\\", "/"); return "/mnt/" + p[0].lower() + p[2:]

def run_texrecon(views, d, name):
    """WSL 에서 texrecon — 결과는 램 디스크(/dev/shm/t4_work/<name>, 없으면 ~/t4_work)에 쓰고 Windows 쪽에서 \\\\wsl.localhost 로 읽음 (Windows 폴더에 쓰면 저장만 103 s).
    터미널 없이(setsid, 진행 표시가 /dev/tty 를 막음)"""
    sh = os.path.join(d, "run_t4.sh")
    with open(sh, "w", newline="\n") as fp:
        fp.write(f"set -e\nW=/dev/shm/t4_work/{name}; [ -d /dev/shm ] && [ $(df -Pm /dev/shm | awk 'NR==2 {{print $4}}') -gt 2000 ] || W=~/t4_work/{name}; rm -rf $W; mkdir -p $W; cd $W\n"
                 f"setsid -w ~/mvs-texturing/build/apps/texrecon/texrecon {wsl(views)} {wsl(os.path.join(d, 'mesh_t4.ply'))} $W/tx --outlier_removal=gauss_clamping --write_timings --no_intermediate_results < /dev/null > run.log 2>&1\n"
                 "echo $W; grep -a 'not been seen' run.log | tail -1\n")
    r = subprocess.run(["wsl.exe", "-d", "Ubuntu-24.04", "--", "bash", wsl(sh)], capture_output=True, env=dict(os.environ, MSYS_NO_PATHCONV="1"))
    o = r.stdout.decode("utf-8", "ignore").replace("\0", "").strip().splitlines()
    if r.returncode != 0 or not o: raise RuntimeError("texrecon 실패: " + r.stdout.decode("utf-8", "ignore")[-500:] + r.stderr.decode("utf-8", "ignore")[-500:])
    home = o[0]; return "\\\\wsl.localhost\\Ubuntu-24.04" + home.replace("/", "\\"), o[-1].strip()

def load_t4(job, out, d, txd, new):
    """texrecon 결과 → 새 vt 출력: 판 · 배경막 등은 바탕(①) 그대로, 칠한 가구 면은 sheet_tx_*.npz/.jpg, 원래 메쉬에서는 그 면을 지움(못 칠한 가구 면은 ① 색 그대로)"""
    import texrecon_run as tr
    from scipy.spatial import cKDTree
    try: import t4_io; rd, conv = t4_io.read_obj_fast, t4_io.convert_atlases                 # 빠른 읽기 · 텍스쳐 동시 변환(있으면)
    except Exception: rd, conv = tr.read_obj, None
    if os.path.isdir(new): shutil.rmtree(new)
    os.makedirs(new)
    for p in glob.glob(os.path.join(out, "*")):
        if os.path.isfile(p) and not os.path.basename(p).startswith("sheet_tx_"): shutil.copy(p, new)
    V, F, drop = tr.base(job, out); fur = np.load(os.path.join(d, "fur_face.npy")); fc = V[F[fur]].astype(np.float64).mean(1); kf = cKDTree(fc)
    obj = rd(os.path.join(txd, "tx.obj")); done = np.zeros(len(fur), bool); k = 0; ntx = 0; jobs = []
    for m, (P, UV, tex) in obj.items():
        if tex is None or not len(P): continue
        dd, ii = kf.query(P.mean(1), distance_upper_bound=2e-4); ok = dd < 2e-4                 # 가림 판단용 판에 칠해진 면은 버림
        if not ok.any(): continue
        P, UV = P[ok], UV[ok]; done[ii[ok]] = True
        np.savez(os.path.join(new, f"sheet_tx_{k:03d}.npz"), v=P.reshape(-1, 3).astype(np.float32), f=np.arange(len(P) * 3).reshape(-1, 3), uv=UV.reshape(-1, 2).astype(np.float32))
        jobs.append((tex, os.path.join(new, f"sheet_tx_{k:03d}.jpg"))); k += 1; ntx += len(P)
    if conv: conv(jobs, 94)
    else:
        import cv2
        for s, t in jobs: cv2.imwrite(t, cv2.imread(s), [cv2.IMWRITE_JPEG_QUALITY, 94])
    nd = drop.copy(); nd[fur[done]] = True; np.save(os.path.join(new, "visual_drop.npy"), nd)
    r = json.load(open(os.path.join(new, "result.json"), encoding="utf-8")) if os.path.exists(os.path.join(new, "result.json")) else {}
    r["t4"] = dict(atlases=k, textured_faces=ntx, furniture_faces=int(len(fur)), furniture_left=int((~done).sum())); json.dump(r, open(os.path.join(new, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    return r["t4"]

if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]; job, out, d, new = a[:4]; opt = lambda k, dft: next((x[len(k) + 3:] for x in sys.argv if x.startswith(f"--{k}=")), dft)
    PD = float(opt("plane-dist", 0.06)); EV = opt("every", "3"); VIEWS = opt("views", None); GLB = opt("glb", None); FULL = opt("full", None); name = os.path.basename(os.path.normpath(d))
    os.makedirs(d, exist_ok=True); T = {}; t0 = time.time()
    pv = None
    if not VIEWS:                                                                               # 사진 고르기 · 노출 맞추기를 따로 시작(메쉬와 동시에)
        pv = subprocess.Popen([PY, "-u", os.path.join(HERE, "fast_views.py"), job, out, d, f"--every={EV}"] + ([f"--full={FULL}"] if FULL else []), stdout=open(os.path.join(d, "views.log"), "w", encoding="utf-8"), stderr=subprocess.STDOUT); VIEWS = os.path.join(d, "views_n")
    m = build_mesh(job, out, d, PD); T["mesh"] = round(time.time() - t0, 1); print("메쉬", m, T["mesh"], "s", flush=True)
    if pv: pv.wait(); T["views"] = round(time.time() - t0, 1); print("사진 끝", T["views"], "s", flush=True)
    if pv and pv.returncode: raise SystemExit("사진 고르기 실패 — " + os.path.join(d, "views.log"))
    t1 = time.time(); txd, seen = run_texrecon(VIEWS, d, name); T["texrecon"] = round(time.time() - t1, 1); print("texrecon", T["texrecon"], "s ·", seen, flush=True)
    t1 = time.time(); L = load_t4(job, out, d, txd, new); T["load"] = round(time.time() - t1, 1); print("옮기기", L, T["load"], "s", flush=True)
    if GLB:
        t1 = time.time(); subprocess.run([PY, os.path.join(HERE, "t4_io.py"), "export", job, new, GLB, "--tex=8192"], check=True); T["glb"] = round(time.time() - t1, 1)   # export_glb.py 와 같은 GLB, 3배 빠름
    T["total"] = round(time.time() - t0, 1); json.dump(dict(time_s=T, mesh=m), open(os.path.join(d, "t4_time.json"), "w"), ensure_ascii=False, indent=1); print(json.dumps(T))
