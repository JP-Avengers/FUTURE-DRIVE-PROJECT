import os
"""shared metrics on the mesh before / after removing the phantom faces.  python metrics.py LAB|CORRIDOR <out dir>"""
import sys, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
job = getattr(s2c, sys.argv[1]); out = sys.argv[2]; d = s2c.load(job); res = {}
for name, ply in (("before", d["mesh"]), ("after", out + "/mesh_fixed.ply")):
    res[name] = dict(violation=s2c.violation_rate(d, ply, d["P_fix"]), components=s2c.components(ply)); print(name, json.dumps(res[name]), flush=True)
json.dump(res, open(out + "/metrics.json", "w"), indent=1)
