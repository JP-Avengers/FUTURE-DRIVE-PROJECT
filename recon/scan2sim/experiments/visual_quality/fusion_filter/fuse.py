"""VoxelBlockGrid (CPU) fusion with the engine's voxel/truncation, weight-thresholded extraction.
fuse(d, P, out_dir, thresholds=(0,3), ks=None, conf_mode=None, depth_max=5.0) -> dict of timings; writes out_dir/mesh_w<thr>.ply (map frame, vertex colours)
One integration pass, several extractions (cheap) -> sweep thresholds.
conf_mode: None = engine keyframe depth as is; "c2" = additionally keep only ARKit confidence==2 pixels; "c2_3m" = conf2 within 3 m, conf1 not used.
"""
import sys, os, time, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, open3d as o3d, s2c
from concurrent.futures import ThreadPoolExecutor
core = o3d.core
DEV = core.Device("CPU:0")

def _conf(d, k):
    f = int(d["odometry"][d["row"][k], 1]); p = os.path.join(d["src"], "confidence", f"{f:06d}.png")
    c = cv2.imread(p, cv2.IMREAD_UNCHANGED)
    return c

def fuse(d, P, out_dir, thresholds=(0, 3), ks=None, conf_mode=None, depth_max=5.0, voxel=0.02, trunc_mult=4.0, block_res=16, pix_off=(0.0, 0.0), log=print):
    os.makedirs(out_dir, exist_ok=True); fr = d["fr"]; w, h, fx, fy, cx, cy = d["K"]
    ks = list(range(len(fr["ids"]))) if ks is None else list(ks)
    intr = core.Tensor(np.array([[fx, 0, cx + pix_off[0]], [0, fy, cy + pix_off[1]], [0, 0, 1]], np.float64))
    vbg = o3d.t.geometry.VoxelBlockGrid(("tsdf", "weight", "color"), (core.float32, core.float32, core.float32), ((1,), (1,), (3,)),
                                        voxel, block_res, 40000, DEV)
    def load(k):
        c = cv2.cvtColor(cv2.imread(fr["color"][k], cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB); dp = cv2.imread(fr["depth"][k], cv2.IMREAD_UNCHANGED)
        if conf_mode:
            cf = _conf(d, k)
            if cf.shape != dp.shape: cf = cv2.resize(cf, (dp.shape[1], dp.shape[0]), interpolation=cv2.INTER_NEAREST)
            keep = (cf == 2) if conf_mode == "c2" else ((cf == 2) & (dp < 3000))
            dp = np.where(keep, dp, 0).astype(np.uint16)
        return np.ascontiguousarray(c), np.ascontiguousarray(dp)
    t0 = time.time(); AHEAD = 4
    with ThreadPoolExecutor(2) as ex:
        q = [ex.submit(load, k) for k in ks[:AHEAD]]; qi = AHEAD
        for i, k in enumerate(ks):
            c, dp = q[i].result()
            if qi < len(ks): q.append(ex.submit(load, ks[qi])); qi += 1
            q[i] = None
            dimg = o3d.t.geometry.Image(core.Tensor(dp)); cimg = o3d.t.geometry.Image(core.Tensor(c))
            ext = core.Tensor(np.linalg.inv(P[k]).astype(np.float64))
            bc = vbg.compute_unique_block_coordinates(dimg, intr, ext, 1000.0, depth_max, trunc_mult)
            vbg.integrate(bc, dimg, cimg, intr, ext, 1000.0, depth_max, trunc_mult)
            if (i + 1) % 500 == 0: log(f"  {i+1}/{len(ks)} ({time.time()-t0:.0f}s)")
    t_int = time.time() - t0; out = dict(integrate_s=round(t_int, 1), frames=len(ks), meshes={})
    for thr in thresholds:
        te = time.time(); m = vbg.extract_triangle_mesh(weight_threshold=float(thr)); tm = m.to_legacy()
        # tensor extraction gives colours in vertex_colors? ensure float 0..1
        ply = os.path.join(out_dir, f"mesh_w{thr}.ply"); o3d.io.write_triangle_mesh(ply, tm)
        out["meshes"][str(thr)] = dict(ply=ply, extract_s=round(time.time() - te, 1), triangles=len(tm.triangles), vertices=len(tm.vertices), has_colors=tm.has_vertex_colors())
    out["total_s"] = round(time.time() - t0, 1); return out

if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(); ap.add_argument("--job", default="lab"); ap.add_argument("--step", type=int, default=1); ap.add_argument("--out", required=True)
    ap.add_argument("--thr", default="0,3"); ap.add_argument("--conf", default=None); ap.add_argument("--off", type=float, default=0.5); ap.add_argument("--depth_max", type=float, default=5.0)
    a = ap.parse_args(); job = s2c.LAB if a.job == "lab" else s2c.CORRIDOR
    d = s2c.load(job); ks = range(0, len(d["t"]), a.step)
    r = fuse(d, d["P_fix"], a.out, [float(x) if '.' in x else int(x) for x in a.thr.split(",")], ks, a.conf, depth_max=a.depth_max, pix_off=(a.off, a.off))
    print(json.dumps(r, indent=1))
    json.dump(r, open(os.path.join(a.out, "fuse_result.json"), "w"), indent=1)
