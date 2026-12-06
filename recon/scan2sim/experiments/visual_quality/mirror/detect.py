"""list every proposal with its evidence scores.  python detect.py <job> <tag> [keyframe step]"""
import sys, json, numpy as np, cv2, time
import mir, vtc, vt
def run(job, step=1, log=lambda s: print(s, flush=True)):
    S = mir.load(job); cam = S["cam"]; walls, planes, th = mir.wall_planes(S, log)
    scene = vtc.Scene(vtc.base_parts(S["G"], ("Visual",))); dc = {}
    def depth_cache(k):
        if k not in dc: dc[k] = vtc.read_depth(cam["depth"][k])
        return dc[k]
    cc = {}
    def color_cache(k):
        if k not in cc: cc[k] = cv2.imread(cam["color"][k])[:, :, ::-1]
        return cc[k]
    ks = list(range(0, len(cam["ids"]), step)); regs = []
    for wi, p in enumerate(walls):
        g = mir.grid(p, S)
        if g is None: continue
        mir.surface(p, g, scene); ev = mir.evidence(p, g, cam, depth_cache, ks); props = mir.proposals(p, g, ev)
        if not props: continue
        off = S["fc"] @ p["n"] - p["d"]; sel = off > 0.05
        vfront = vtc.Scene([(S["V"], S["F"][sel], S["C"], None, -1)])
        for r in props: r.update(wall=wi, n=np.round(p["n"], 3).tolist(), d=round(float(p["d"]), 3), wall_area=round(p["area"], 1), p=p, g=g)
        mir.mirror_scores(p, g, cam, depth_cache, ks, props, vfront, scene, S["fn"])
        mir.photo_scores(p, g, cam, depth_cache, color_cache, ks, props, scene); regs += props
        log(f"   wall {wi}: grid {g['nx']}x{g['ny']} frames {ev['frames']} proposals {len(props)}")
    return S, walls, regs
if __name__ == "__main__":
    job, tag = sys.argv[1:3]; step = int(sys.argv[3]) if len(sys.argv) > 3 else 1; t0 = time.time()
    S, walls, regs = run(job, step)
    for r in regs:
        s = r["score"]
        print(f"wall {r['wall']:2d} d={r['d']:+.2f} A={r['wall_area']:5.1f} | x {r['x']} z {r['z']} area {r['area']:.2f} fill {r['box_fill']} | enc {r['enclosed']} known {r['ring_known']} sides {r['sides']} floor {int(r['reaches_floor'])} | agree {r['agree_rate']} thr {r['through_rate']} nod {r['nodepth_rate']} thrcells {r['through_cells']} | {s} | photo {r['photo']}")
    json.dump([{k: v for k, v in r.items() if k not in ("mask", "sl", "p", "g", "_K", "_obs")} for r in regs], open(f"props_{tag}.json", "w"), indent=1)
    print("%.0f s" % (time.time() - t0))
