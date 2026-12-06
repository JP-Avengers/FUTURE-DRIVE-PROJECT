"""Measure a pose file against the engine's poses with the shared metrics and make the pictures.
    python evaluate.py <job> <out_dir with poses.npy> [viewpoints, default 79,1446,0]
writes <out_dir>/metrics.json, <out_dir>/build/mesh_raw.ply, <out_dir>/compare.png, <out_dir>/compare_zoom.png"""
import sys, os, json, time
import numpy as np, cv2
import pfeat as pf, s2c

def strict_curve(d, P, near=0.10, step=8, max_pairs=500, seed=0):
    """NOT the shared metric: the same pairs test as s2c.driftcurve (a pair counts when >= 50 % of the projected points are within 40 cm),
    but the per-pair error is the median over points within `near` (10 cm) only - leaves out points that one frame sees and the other has
    occluded (under a desk, inside a shelf), which the 40 cm test lets through"""
    fr = d["fr"]; w, h, fx, fy, cx, cy = d["K"]; ks = np.arange(0, len(fr["ids"]), step); t = d["t"][ks]
    u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8)); u, v = u.ravel(), v.ravel(); D = [s2c.depth(d, k) for k in ks]
    def pair(a, b):
        z = D[a][v, u]; m = (z > 0.3) & (z < 3.5); z = z[m]
        if len(z) < 100: return None
        X = np.stack([(u[m] - cx) / fx * z, (v[m] - cy) / fy * z, z], 1) @ P[ks[a]][:3, :3].T + P[ks[a]][:3, 3]
        Xc = (X - P[ks[b]][:3, 3]) @ P[ks[b]][:3, :3]; zz = Xc[:, 2]; ok = zz > 0.3
        uu, vv = np.round(Xc[ok, 0] / zz[ok] * fx + cx).astype(int), np.round(Xc[ok, 1] / zz[ok] * fy + cy).astype(int); zz = zz[ok]
        inb = (uu >= 2) & (uu < w - 2) & (vv >= 2) & (vv < h - 2)
        if inb.sum() < 120: return None
        dd = D[b][vv[inb], uu[inb]]; val = dd > 0.3; e = np.abs(zz[inb][val] - dd[val]); nr = e < 0.4
        if nr.sum() < 80 or nr.mean() < 0.5: return None
        s = e < near
        return float(np.median(e[s])) if s.sum() >= 40 else None
    rng = np.random.default_rng(seed); out = []
    for lo, hi in s2c.BINS:
        I, J = np.nonzero((t[None, :] - t[:, None] > lo) & (t[None, :] - t[:, None] <= hi))
        if not len(I): continue
        sel = rng.permutation(len(I))[:3000]; r = []
        for a, b in zip(I[sel], J[sel]):
            e = pair(a, b)
            if e is not None: r.append(e)
            if len(r) >= max_pairs: break
        out.append(dict(gap_s=f"{lo}-{hi}", pairs=len(r), med_cm=round(100 * float(np.median(r)), 2) if len(r) >= 20 else None))
    return out

if __name__ == "__main__":
    job, out = sys.argv[1], sys.argv[2]; ks = [int(k) for k in (sys.argv[3] if len(sys.argv) > 3 else "79,1446,0").split(",")]
    d = s2c.load(job); P = np.load(os.path.join(out, "poses.npy")); P0 = d["P_fix"]; res = {}
    for nm, PP in (("before", P0), ("after", P)):
        c = s2c.driftcurve(d, PP); sc = strict_curve(d, PP); res[nm] = dict(drift_score=s2c.drift_score(c), drift_curve=c, strict_10cm_curve_not_shared_metric=sc, strict_10cm_score=s2c.drift_score(sc))
    t0 = time.time(); ply = s2c.build_mesh(d, P, os.path.join(out, "build")); res["mesh_build_s"] = round(time.time() - t0, 1)
    res["before"].update(violation=s2c.violation_rate(d, d["mesh"], P0), components=s2c.components(d["mesh"]))
    res["after"].update(violation=s2c.violation_rate(d, ply, P), components=s2c.components(ply))
    json.dump(res, open(os.path.join(out, "metrics.json"), "w"), indent=1)
    for nm in ("before", "after"): print(nm, res[nm]["drift_score"], [(x["gap_s"], x["pairs"], x["med_cm"], x["p90_cm"]) for x in res[nm]["drift_curve"]]); print("   strict(10cm, not shared):", res[nm]["strict_10cm_score"], [(x["gap_s"], x["med_cm"]) for x in res[nm]["strict_10cm_curve_not_shared_metric"]]); print("  ", res[nm]["violation"], res[nm]["components"])
    items = [("baseline", d["mesh"], P0), ("pose_features", ply, P)]
    s2c.compare(d, items, ks, os.path.join(out, "compare.png"))
    # zoomed pictures: the same viewpoints rendered at 1600x1200, centre crop 800x600 (furniture detail)
    fr = s2c.read_frames(d["video"], [d["row"][k] for k in ks]); sc = [(n, s2c.scene_from_ply(p), PP) for n, p, PP in items]; rows = []
    for k in ks:
        row = [np.ascontiguousarray(cv2.resize(fr[int(d["row"][k])], (1600, 1200), interpolation=cv2.INTER_AREA)[300:900, 400:1200])] + [np.ascontiguousarray(s.view(PP[k], d["K"], (1600, 1200))[0][300:900, 400:1200]) for n, s, PP in sc]
        for im, lab in zip(row, [f"photo #{k} (centre x2)", "baseline", "pose_features"]): cv2.rectangle(im, (0, 0), (12 * len(lab) + 10, 26), (0, 0, 0), -1); cv2.putText(im, lab, (6, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        rows.append(np.hstack(row))
    cv2.imwrite(os.path.join(out, "compare_zoom.png"), np.vstack(rows)[:, :, ::-1]); print("pictures done")
