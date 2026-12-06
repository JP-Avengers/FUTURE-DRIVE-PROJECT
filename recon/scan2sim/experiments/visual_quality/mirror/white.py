import os
"""white-pixel % from the keyframe viewpoints (same loop as common/cmpv.py: every N//150-th keyframe, 160x120), split by what was added.  python white.py <job> <out dir>"""
import sys, json, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, cmpv
job, out = sys.argv[1:3]; cam = vtc.cameras(job); N = len(cam["ids"])
G, before, both = cmpv.scenes(job, out, sheets=True, backdrop=True); _, _, mirror_only = cmpv.scenes(job, out, sheets=True, backdrop=False); _, _, backdrop_only = cmpv.scenes(job, out, sheets=False, backdrop=True)
cnt = dict(before=0, mirror_only=0, backdrop_only=0, mirror_and_backdrop=0); n = 0; views = 0
for k in range(0, N, max(1, N // 150)):
    for name, s in (("before", before), ("mirror_only", mirror_only), ("backdrop_only", backdrop_only), ("mirror_and_backdrop", both)):
        _, hit, _ = s.view(cam["T"][k], cam["K"], (160, 120)); cnt[name] += int((~hit).sum())
    n += 160 * 120; views += 1
res = dict(views=views, **{k + "_white_pct": round(100 * v / n, 3) for k, v in cnt.items()}); print(json.dumps(res)); json.dump(res, open(out + "/white.json", "w"), indent=1)
