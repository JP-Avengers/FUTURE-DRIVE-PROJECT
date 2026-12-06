import os
import sys, json, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
sys.path.insert(0, r"<SCRATCH>/vt2/floaters"); import clean
job = {"lab": s2c.LAB, "cor": s2c.CORRIDOR}[sys.argv[1]]
st, f = clean.clean(job + "/build/mesh_raw.ply", f"<SCRATCH>/vt2/floaters/out_{sys.argv[1]}")
print(json.dumps(st, indent=1))
pickle.dump({"walls": [{k: v for k, v in p.items() if k not in ("cells", "occ")} for p in f["walls"].planes]}, open(f"walls_{sys.argv[1]}.pkl", "wb"))
