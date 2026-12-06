import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
F3 = "<SCRATCH>/vt/one_first3/build/mesh_raw.ply"
d = s2c.load(s2c.LAB)
s2c.compare(d, [("whole 12 min", d["mesh"], d["P_fix"]), ("first 3 min only", F3, d["P_fix"])], [447,1183,1278], "vcmp_a.png", size=(560, 420))
s2c.compare(d, [("whole 12 min", d["mesh"], d["P_fix"]), ("first 3 min only", F3, d["P_fix"])], [815,1032,1650], "vcmp_b.png", size=(560, 420))
