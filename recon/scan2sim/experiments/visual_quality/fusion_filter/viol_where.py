import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, open3d as o3d, s2c
d = s2c.load(s2c.LAB); P = d["P_fix"]; w,h,fx,fy,cx,cy = d["K"]
def viol(ply, n=200000):
    V = np.asarray(o3d.io.read_triangle_mesh(ply).vertices); V = V[np.random.default_rng(0).permutation(len(V))[:n]].astype(np.float32)
    vi = np.zeros(len(V), np.int32)
    for k in range(0, len(P), 10):
        X = (V - P[k][:3,3].astype(np.float32)) @ P[k][:3,:3].astype(np.float32); z = X[:,2]; ok = (z>.3)&(z<4)
        uu = np.round(X[:,0]/np.maximum(z,1e-3)*fx+cx).astype(int); vv = np.round(X[:,1]/np.maximum(z,1e-3)*fy+cy).astype(int)
        ok &= (uu>=0)&(uu<w)&(vv>=0)&(vv<h); idx = np.nonzero(ok)[0]; dd = s2c.depth(d,k)[vv[idx],uu[idx]]
        vi[idx[(dd>.3)&(dd>z[idx]+.05)]] += 1
    return V, vi>=3
Vt, mt = viol("out_sub8/mesh_w0.ply")  # tensor sub8
Vl, ml = viol("sub_legacy.ply")
for nm, V, m in (("tensor", Vt, mt), ("legacy", Vl, ml)):
    print(nm, m.mean()*100, "z of violating verts quantiles", np.round(np.percentile(V[m,2],[5,25,50,75,95]),2), "all", np.round(np.percentile(V[:,2],[5,25,50,75,95]),2))
# distance of tensor violators to legacy surface
sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(o3d.io.read_triangle_mesh("sub_legacy.ply")))
dd = sc.compute_distance(o3d.core.Tensor(Vt)).numpy()
print("tensor violators: dist to legacy surface med %.1f mm, >2cm %.1f%%; non-violators med %.1f mm" % (1000*np.median(dd[mt]), 100*(dd[mt]>.02).mean(), 1000*np.median(dd[~mt])))
