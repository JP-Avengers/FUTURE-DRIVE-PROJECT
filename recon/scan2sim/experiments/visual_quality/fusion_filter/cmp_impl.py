import sys, os, json, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2, open3d as o3d, s2c, fuse
def surf_dist(a, b, n=200000, seed=0):
    """symmetric surface distance (mm): points sampled uniformly on mesh a -> distance to surface b"""
    A = o3d.io.read_triangle_mesh(a); B = o3d.io.read_triangle_mesh(b)
    out = {}
    for nm, X, Y in (("a2b", A, B), ("b2a", B, A)):
        pts = np.asarray(X.sample_points_uniformly(n).points, np.float32)
        sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(Y))
        dd = sc.compute_distance(o3d.core.Tensor(pts)).numpy()
        out[nm] = dict(med_mm=round(1000*float(np.median(dd)),2), p90_mm=round(1000*float(np.percentile(dd,90)),1), gt5cm_pct=round(100*float((dd>.05).mean()),2))
    return out
def legacy(d, P, ks, out):
    fr = d["fr"]; w,h,fx,fy,cx,cy = d["K"]; intr = o3d.camera.PinholeCameraIntrinsic(w,h,fx,fy,cx,cy)
    vol = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=0.02, sdf_trunc=0.08, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
    t=time.time()
    for k in ks:
        c = cv2.cvtColor(cv2.imread(fr["color"][k]), cv2.COLOR_BGR2RGB); dp = cv2.imread(fr["depth"][k], cv2.IMREAD_UNCHANGED)
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(np.ascontiguousarray(c)), o3d.geometry.Image(np.ascontiguousarray(dp)), depth_scale=1000.0, depth_trunc=5.0, convert_rgb_to_intensity=False)
        vol.integrate(rgbd, intr, np.linalg.inv(P[k]))
    m = vol.extract_triangle_mesh(); o3d.io.write_triangle_mesh(out, m); return time.time()-t
if __name__ == "__main__":
    d = s2c.load(s2c.LAB); ks = list(range(0, 1999, 8)); P = d["P_fix"]
    tl = legacy(d, P, ks, "sub_legacy.ply"); r = fuse.fuse(d, P, "sub_tensor", [0], ks)
    print("legacy s", round(tl,1), "tensor s", r["total_s"], r["meshes"]["0"]["triangles"], len(o3d.io.read_triangle_mesh("sub_legacy.ply").triangles))
    print(json.dumps(surf_dist("sub_legacy.ply", "sub_tensor/mesh_w0.ply")))
    for p in ("sub_legacy.ply", "sub_tensor/mesh_w0.ply"): print(p, s2c.violation_rate(d, p, P), s2c.components(p))
