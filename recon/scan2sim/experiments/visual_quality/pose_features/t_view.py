import sys, numpy as np, cv2, pickle
import pfeat as pf, s2c
d = s2c.load(s2c.LAB); E = pickle.load(open("cache/edges_lab.pkl","rb")); A = E["A"]; pairs = E["pairs"]; t = d["t"]
acc = {(e["a"], e["b"]) for e in E["edges"]}; gap = t[A[pairs[:,1]]] - t[A[pairs[:,0]]]
print("pairs by gap bin: total / accepted")
for lo, hi in s2c.BINS:
    m = (gap>lo)&(gap<=hi); print(lo, hi, int(m.sum()), sum((a,b) in acc for a,b in pairs[m]))
rng = np.random.default_rng(1); sel = [i for i in rng.permutation(len(pairs)) if 120 < gap[i] < 480 and tuple(pairs[i]) not in acc][:10]
rows = []
for i in sel:
    a, b = pairs[i]; ia, ib = s2c.color_small(d, A[a])[:, :, ::-1], s2c.color_small(d, A[b])[:, :, ::-1]
    r = cv2.resize(np.hstack([ia, ib]), None, fx=1.6, fy=1.6); cv2.putText(r, f"{A[a]} - {A[b]} gap {gap[i]:.0f}s", (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,255), 1); rows.append(r)
cv2.imwrite("dbg_fail.jpg", np.vstack([np.hstack(rows[:5]), np.hstack(rows[5:])]) if 0 else np.vstack(rows))
