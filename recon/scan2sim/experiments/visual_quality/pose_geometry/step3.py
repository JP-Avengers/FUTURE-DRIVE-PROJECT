import sys, time, numpy as np, pickle
from concurrent.futures import ThreadPoolExecutor
from fraglib import *
import reglib as rl
job, out = sys.argv[1], sys.argv[2]; max_s = float(sys.argv[3]); lam_c = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0; tag = sys.argv[5] if len(sys.argv) > 5 else "geo"
os.makedirs(out, exist_ok=True)
t0 = time.time(); d = s2c.load(job); F = Frames(d); P = d["P_fix"]
segs, jumps = cut_fragments(d, max_s); t = d["t"]
cf = os.path.join(out, "clouds.pkl")
if os.path.exists(cf): raw = pickle.load(open(cf, "rb"))
else:
    pcs = [frag_cloud(F, P, s) for s in segs]; raw = [(np.asarray(p.points), np.asarray(p.colors), np.asarray(p.normals)) for p in pcs]; pickle.dump(raw, open(cf, "wb"))
print("fragments", len(segs), "clouds", round(time.time() - t0, 1), flush=True)
cl = []
for X, C, N in raw:
    c = rl.Cloud(X, N, C.mean(1)); c.G = rl.color_gradients(c.X, c.N, c.I, c.tree) if lam_c > 0 and len(X) > 20 else None; cl.append(c)
print("trees/gradients", round(time.time() - t0, 1), flush=True)
def keys(c, cell=0.25):
    ax = np.argmax(np.abs(c.N), 1); sg = (c.N[np.arange(len(c.N)), ax] > 0).astype(np.int64); q = np.floor(c.X / cell).astype(np.int64) + 512
    return set((((q[:, 0] * 1024 + q[:, 1]) * 1024 + q[:, 2]) * 6 + ax * 2 + sg).tolist())
ks = [keys(c) if len(c.X) else set() for c in cl]; n = len(cl); cand = []
for i in range(n):
    for j in range(i + 1, n):
        ov = len(ks[i] & ks[j]) / max(1, min(len(ks[i]), len(ks[j])))
        if ov > (0.2 if j > i + 1 else 0.05): cand.append((i, j, ov))
print("candidates", len(cand), flush=True)
LEVELS = [(0.25, 8), (0.12, 8), (0.06, 10), (0.04, 10)]
def work(c):
    i, j, ov = c; ta = time.time(); r = dict(i=i, j=j, ov=ov, ok=False, gap=float(t[segs[j][0]] - t[segs[i][-1]]))
    L0 = rl.linearise(cl[j], cl[i], np.eye(4), 0.04)
    a = rl.icp_prior(cl[j], cl[i], np.eye(4), LEVELS, lam_c=lam_c)
    if a is None or L0 is None: return r
    T, (H, g, st) = a; r.update(ok=True, T=T, H=H, g=g, st=st, st0=L0[2])
    c0 = st["c"]; r["shift_cm"] = 100 * float(np.linalg.norm(T[:3, :3] @ c0 + T[:3, 3] - c0)); r["ang"] = T_angle_deg(T)
    r["res0"], r["np0"] = frag_resid(F, P, segs[i], segs[j]); r["res1"], r["np1"] = frag_resid(F, P, segs[i], segs[j], None, T); r["sec"] = time.time() - ta
    return r
t1 = time.time()
with ThreadPoolExecutor(4) as ex: res = list(ex.map(work, cand))
print("registration", round(time.time() - t1, 1), "ok", sum(r["ok"] for r in res), flush=True)
pickle.dump(dict(res=res, segs=segs, jumps=jumps), open(os.path.join(out, f"edges_{tag}.pkl"), "wb"))
f = lambda x: "  -  " if x is None else f"{100*x:5.1f}"
for r in res[:: max(1, len(res) // 60)]:
    if r["ok"]:
        s = r["st"]; lam = np.linalg.eigvalsh(s["Ncov"])
        print(f"{r['i']:3d}-{r['j']:3d} gap {r['gap']:5.0f}s ov {r['ov']:.2f} n {r['st0']['n']:5d}->{s['n']:5d} frac {s['frac']:.2f} rms {100*r['st0']['rms']:.1f}->{100*s['rms']:.1f} shift {r['shift_cm']:5.1f}cm {r['ang']:4.1f}deg lam {lam[0]:.2f} {lam[1]:.2f} | resid {f(r['res0'])} -> {f(r['res1'])} ({r['np1']}) {r['sec']:.1f}s")
ok = [r for r in res if r["ok"] and r["res0"] is not None and r["res1"] is not None and r["j"] > r["i"] + 1]
a, b = np.array([r["res0"] for r in ok]), np.array([r["res1"] for r in ok]); print("loop pairs with dense check", len(ok), "resid median before/after cm", round(100 * np.median(a), 2), round(100 * np.median(b), 2), "improved", int((b < a).sum()), "worse by >0.5cm", int((b > a + 0.005).sum()))
