"""두 결과를 부분별로 합침: 바탕 결과(A)를 그대로 두고, 다른 결과(B)에서 고른 판만 가져옴. 둘은 같은 작업(같은 Visual 메쉬)에서 나온 것이어야 함.
python merge_parts.py <작업> <A: 바탕 vt 출력> <B: 가져올 vt 출력> <새 출력> --swap=12 [--add=22] [--b-before=<B 에서 그 판을 만들기 전 단계의 출력>]
 --swap: 같은 번호의 판을 B 것으로 바꿈(바닥처럼 두 결과에 같은 평면이 있을 때). 그 평면에 붙은 원래 면(3 cm 안, 같은 쪽을 봄)을 지울지는 B 를 따르되, A 가 다른 까닭으로 지운 것은 그대로 지움.
 --add: B 에만 있는 판을 덧붙임(문처럼). 그 판 때문에 B 가 지운 면(--b-before 단계에는 있고 B 에는 없는 면 가운데 판에서 10 cm 안)을 같이 지움.
까닭: 연구실을 실행기로 처음부터 다시 만든 것을 사용자가 보고 "바닥이랑 문은 다시 만든 것이 낫고, 의자 · 책상 모서리 같은 나머지는 아까 것이 훨씬 낫다"고 함."""
import sys, os, json, shutil, glob
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, vtc, vt
from scipy.spatial import cKDTree
opt = lambda k: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), ""); job, A, B, out = [a for a in sys.argv[1:] if not a.startswith("--")][:4]; ids = lambda s: [int(x) for x in s.split(",") if x]
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; c, n, ar = vt.face_data(V, F); dA, dB = np.load(os.path.join(A, "visual_drop.npy")), np.load(os.path.join(B, "visual_drop.npy")); rA, rB = (json.load(open(os.path.join(d, "result.json"), encoding="utf-8")) for d in (A, B))
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(A, out); drop = dA.copy(); sh = lambda d, i: os.path.join(d, f"sheet_{i:03d}")
for i in ids(opt("swap")):
    sa, sb = rA["sheets"][i], rB["sheets"][i]; assert sa["kind"] == sb["kind"] and abs(sa["d"] - sb["d"]) < 0.02 and float(np.dot(sa["n"], sb["n"])) > 0.99, "같은 평면이 아님"
    for e in (".npz", ".jpg"): shutil.copy(sh(B, i) + e, sh(out, i) + e)
    on = (np.abs(c @ np.array(sb["n"]) - sb["d"]) < 0.03) & (n @ np.array(sb["n"]) > 0.7); b0 = np.load(os.path.join(opt("b-first") or B, "visual_drop.npy")); a0 = np.load(os.path.join(opt("a-first"), "visual_drop.npy")) if opt("a-first") else None
    new = np.where(on, b0 | (dA & ~a0 if a0 is not None else False), drop); print(f"판 {i} 바꿈 · 그 평면의 면 {int(on.sum())} 가운데 지움이 달라진 면 {int((new != drop).sum())}"); drop = new; rA["sheets"][i] = sb
bb = np.load(os.path.join(opt("b-before"), "visual_drop.npy")) if opt("b-before") else None
for i in ids(opt("add")):
    k = len(rA["sheets"]); v = np.load(sh(B, i) + ".npz")["v"]
    for e in (".npz", ".jpg"): shutil.copy(sh(B, i) + e, sh(out, k) + e)
    rA["sheets"].append(rB["sheets"][i])
    if bb is not None:
        cand = np.flatnonzero(dB & ~bb & ~drop); near = cKDTree(v).query(c[cand], distance_upper_bound=0.10)[0] < 0.10; drop[cand[near]] = True; print(f"판 {i} 덧붙임(→ {k}) · 같이 지운 면 {int(near.sum())}")
np.save(os.path.join(out, "visual_drop.npy"), drop); rA["merged"] = dict(base=os.path.basename(A), other=os.path.basename(B), swap=ids(opt("swap")), add=ids(opt("add"))); json.dump(rA, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
