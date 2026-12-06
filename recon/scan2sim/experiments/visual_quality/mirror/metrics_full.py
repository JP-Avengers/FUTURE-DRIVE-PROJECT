import os
"""violation rate on ALL vertices (the shared default samples 200000 at random, and the sample differs once faces are removed -> +-0.03 % noise)"""
import sys, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
job = getattr(s2c, sys.argv[1]); out = sys.argv[2]; d = s2c.load(job); res = {}
for name, ply in (("before", d["mesh"]), ("after", out + "/mesh_fixed.ply")):
    res[name] = s2c.violation_rate(d, ply, d["P_fix"], n_vert=10**8); print(name, json.dumps(res[name]), flush=True)
json.dump(res, open(out + "/metrics_full.json", "w"), indent=1)
