import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import s2c
job = s2c.LAB if sys.argv[1] == "lab" else s2c.CORRIDOR; d = s2c.load(job); P = d["P_fix"]
png = sys.argv[2]; ks = [int(x) for x in sys.argv[3].split(",")]
items = []
for a in sys.argv[4:]:
    lab, p = a.split("=", 1); items.append((lab, p, P))
s2c.compare(d, items, ks, png)
print(png)
