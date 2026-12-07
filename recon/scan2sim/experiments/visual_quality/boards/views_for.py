import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, vtc
job, out = sys.argv[1:3]; cam = vtc.cameras(job); T = cam["T"]; cen = T[:, :3, 3]; fwd = T[:, :3, 2]; ks = []
bad = lambda k: any(abs(k - b) < 40 for b in (0, 1450, 1776, 1920))
for s in json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))["panels"]:
    mu, nf = np.array(s["center"]), np.array(s["n"]); dv = mu - cen; dist = np.linalg.norm(dv, axis=1); look = (dv * fwd).sum(1) / dist; front = -(dv @ nf) / dist
    sc = np.where((dist > 1.2) & (dist < 3.2) & (look > 0.9) & (front > 0.35), look + front - 0.2 * np.abs(dist - 2.0), -9)
    for k in np.argsort(-sc):
        if sc[k] > -9 and not bad(int(k)): ks.append(int(k)); break
print(" ".join(map(str, ks)))
