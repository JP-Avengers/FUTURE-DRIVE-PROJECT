"""detection sensitivity with keyframe subsets the report did not try (other offsets, other steps). Uses the report's own detect.run / mir.judge unchanged."""
import sys, json, builtins
M = r"<SCRATCH>/vt2/mirror"; sys.path.insert(0, M)
import mir, detect
LAB = r"<SCRATCH>/lab/base"
for step, off in [tuple(int(x) for x in a.split(":")) for a in sys.argv[1:]]:
    detect.range = lambda a, b, s, off=off: builtins.range(off, b, s)          # detect.run builds ks = range(0, N, step)
    S, walls, regs = detect.run(LAB, step, log=lambda s: None); labs = [(mir.judge(r), r) for r in regs]
    m = [r for (l, t), r in labs if l == "mirror"]; best = max(regs, key=lambda r: (r["wall"] == 16) * 0 + (2.4 < r["x"][0] < 3.4 and abs(r["d"] + 3.18) < 0.2) * 1.0, default=None)
    cand = [(mir.judge(r), r) for r in regs if abs(r["d"] + 3.18) < 0.25 and r["x"][0] < 3.3 and r["x"][1] > 2.7 and r["z"][1] > 0.9 and r["z"][0] < 1.9]
    print(f"step {step} offset {off}: proposals {len(regs)} mirrors {len(m)} glass {sum(1 for (l, t), r in labs if l == 'glass')}", flush=True)
    for r in m: print("    MIRROR wall d", r["d"], "x", r["x"], "z", r["z"], "area", r["area"], "pts/frames", r["score"].get("points"), r["score"].get("frames"), "ray", r["score"].get("ray_agree"), "ncc", r["photo"].get("ncc_med"), r["photo"].get("frames"))
    for (l, t), r in cand:
        if l != "mirror": print("    region at the true mirror place NOT accepted: d", r["d"], "x", r["x"], "z", r["z"], "area", r["area"], "fails", [k for k, v in t.items() if not v], "pts/frames", r["score"].get("points"), r["score"].get("frames"), "ray", r["score"].get("ray_agree"), "ncc", r["photo"].get("ncc_med"), r["photo"].get("frames"))
