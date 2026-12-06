"""paired per-pair drift: same pairs, both pose sets -> how many pairs got better / worse; where the poses moved most"""
import sys, json, os
import numpy as np
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
R = r"<SCRATCH>/vt2/pose_features"
d = s2c.load(s2c.LAB); P0 = d["P_fix"]; P1 = np.load(os.path.join(R, "out_lab", "poses.npy")); t = d["t"]
mv = np.linalg.norm(P1[:, :3, 3] - P0[:, :3, 3], axis=1)
print("moved > 20 cm:", int((mv > 0.2).sum()), "keyframes; runs:", end=" ")
idx = np.nonzero(mv > 0.2)[0]; runs = np.split(idx, np.nonzero(np.diff(idx) > 1)[0] + 1) if len(idx) else []
print([(int(r[0]), int(r[-1]), round(100 * float(mv[r].max()), 1)) for r in runs])
print("moved > 10 cm:", int((mv > 0.1).sum()), " argmax", int(mv.argmax()), round(100 * float(mv.max()), 1))
dz = P1[:, 2, 3] - P0[:, 2, 3]; print("height change cm: med %.2f min %.2f max %.2f" % (100 * np.median(dz), 100 * dz.min(), 100 * dz.max()))
def run(step, seed):
    fr = d["fr"]; w, h, fx, fy, cx, cy = d["K"]; ks = np.arange(0, len(fr["ids"]), step); tt = t[ks]
    u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8)); u, v = u.ravel(), v.ravel(); D = [s2c.depth(d, k) for k in ks]
    def pair(P, a, b):
        z = D[a][v, u]; m = (z > 0.3) & (z < 3.5); z = z[m]
        if len(z) < 100: return None
        X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ P[ks[a]][:3, :3].T + P[ks[a]][:3, 3]
        Xc = (X - P[ks[b]][:3, 3]) @ P[ks[b]][:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
        uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
        inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
        if inb.sum() < 120: return None
        dd = D[b][vv[inb], uu[inb]]; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); near = e < 0.4
        if near.sum() < 80 or near.mean() < 0.5: return None
        return float(np.median(e[near]))
    rng = np.random.default_rng(seed); out = []
    for lo, hi in s2c.BINS:
        I, J = np.nonzero((tt[None, :] - tt[:, None] > lo) & (tt[None, :] - tt[:, None] <= hi)); sel = rng.permutation(len(I))[:3000]; r = []
        for a, b in zip(I[sel], J[sel]):
            e0, e1 = pair(P0, a, b), pair(P1, a, b)
            if e0 is not None and e1 is not None: r.append((e0, e1, ks[a], ks[b]))
        r = np.array(r); e0, e1 = 100 * r[:, 0], 100 * r[:, 1]; dlt = e1 - e0
        worst = np.argsort(-dlt)[:3]
        out.append(dict(gap=f"{lo}-{hi}", pairs_both_valid=len(r), med_before=round(float(np.median(e0)), 2), med_after=round(float(np.median(e1)), 2),
                        better_gt_0p5cm_pct=round(100 * float((dlt < -0.5).mean()), 1), worse_gt_0p5cm_pct=round(100 * float((dlt > 0.5).mean()), 1), worse_gt_2cm_pct=round(100 * float((dlt > 2).mean()), 1),
                        better_gt_2cm_pct=round(100 * float((dlt < -2).mean()), 1), worst=[(int(r[i, 2]), int(r[i, 3]), round(float(e0[i]), 1), round(float(e1[i]), 1)) for i in worst]))
        print(out[-1], flush=True)
    return out
res = dict(step8_seed0=run(8, 0))
json.dump(res, open("v6_paired.json", "w"), indent=1)
