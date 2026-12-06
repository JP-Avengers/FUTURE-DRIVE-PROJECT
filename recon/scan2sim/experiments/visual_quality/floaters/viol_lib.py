import os
import sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
def flags(d, P, V, every=10, margin=0.05, min_frames=3):
    """paired version of s2c.violation_rate: per-vertex bool (>= min_frames keyframes saw through the vertex) on exactly the vertices given"""
    V = V.astype(np.float32); w, h, fx, fy, cx, cy = d["K"]; viol = np.zeros(len(V), np.int32)
    for k in range(0, len(P), every):
        X = (V - P[k][:3, 3].astype(np.float32)) @ P[k][:3, :3].astype(np.float32); z = X[:, 2]; ok = (z > 0.3) & (z < 4.0)
        uu, vv = np.round(X[:, 0] / np.maximum(z, 1e-3) * fx + cx).astype(int), np.round(X[:, 1] / np.maximum(z, 1e-3) * fy + cy).astype(int)
        ok &= (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h); idx = np.nonzero(ok)[0]
        dd = s2c.depth(d, k)[vv[idx], uu[idx]]; val = dd > 0.3; viol[idx[val & (dd > z[idx] + margin)]] += 1
    return viol >= min_frames
