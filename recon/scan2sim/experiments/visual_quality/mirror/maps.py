"""dump per-wall evidence maps to pictures (exploration)"""
import sys, json, numpy as np, cv2, time
import mir, vtc, vt
job = sys.argv[1]; tag = sys.argv[2]; step = int(sys.argv[3]) if len(sys.argv) > 3 else 2
S = mir.load(job); cam = S["cam"]; walls, planes, th = mir.wall_planes(S, print)
scene = vtc.Scene(vtc.base_parts(S["G"], ("Visual",)))
dc = {}
def depth_cache(k):
    if k not in dc: dc[k] = vtc.read_depth(cam["depth"][k])
    return dc[k]
ks = list(range(0, len(cam["ids"]), step)); t0 = time.time()
for i, p in enumerate(walls):
    g = mir.grid(p, S)
    if g is None: continue
    mir.surface(p, g, scene); ev = mir.evidence(p, g, cam, depth_cache, ks)
    seen = np.maximum(ev["seen"], 1)
    def gray(a, m=1.0): return cv2.cvtColor((np.clip(a / m, 0, 1) * 255).astype(np.uint8), cv2.COLOR_GRAY2RGB)
    tiles = [(np.clip(g["col"], 0, 1) * 255).astype(np.uint8), gray(g["sup"].astype(float)), gray(ev["seen"], 60), gray(ev["through"] / seen * (ev["seen"] >= 3)), gray(ev["nodepth"] / seen * (ev["seen"] >= 3)), gray(ev["agree"] / seen * (ev["seen"] >= 3)), gray(np.clip(g["tback"], 0, 3) * np.isfinite(g["tback"]), 3)]
    names = ["mesh colour", "sup", "seen/60", "through rate", "nodepth rate", "agree rate", "tback/3m"]
    rows = []
    for t, nm in zip(tiles, names):
        t = mir.up(t, 2).copy(); cv2.putText(t, nm, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 80, 80), 1); rows.append(t); rows.append(np.full((3, t.shape[1], 3), 90, np.uint8))
    cv2.imwrite(f"maps_{tag}_{i:02d}.png", np.vstack(rows)[:, :, ::-1])
    print(i, "n", np.round(p["n"], 2), "d %.2f" % p["d"], "area %.1f" % p["area"], "grid", g["nx"], g["ny"], "frames", ev["frames"], "sup m2 %.1f" % (g["sup"].sum() * mir.CELL ** 2), "through cells(>=3 & rate>.5)", int(((ev["through"] >= 3) & (ev["through"] > 0.5 * ev["seen"])).sum()), "%.0fs" % (time.time() - t0), flush=True)
