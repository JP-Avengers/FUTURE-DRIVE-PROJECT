"""Video frames are not taken at the instant of the pose/depth of the same row (measured: the image of row r fits the pose of row r+1), and the sensor
is a rolling shutter. Correct each keypoint to the keyframe instant using the camera's own velocity from the 60 Hz ARKit odometry:
a keypoint seen at time (row + tau) rows is moved along the camera motion back to the keyframe time, and re-lifted with the keyframe depth."""
import numpy as np
from scipy.spatial.transform import Rotation as Rot
S = np.eye(3)                      # Stray odometry quaternions are already camera-optical -> world (the engine uses them as is)

def cam_velocity(d):
    """per keyframe: (w, v) = rotation vector and translation per video row of the camera, expressed in the keyframe's optical camera frame:
    a point fixed in the world moves in camera coordinates; camera(row+tau) pose in camera(row) frame ~ [Exp(w tau), v tau]"""
    od = d["odometry"]; n = len(od); r = np.asarray(d["row"]); a = np.clip(r - 1, 0, n - 1); b = np.clip(r + 2, 0, n - 1); span = np.maximum(b - a, 1)[:, None]
    Ra = Rot.from_quat(od[a, 5:9]).as_matrix(); Rb = Rot.from_quat(od[b, 5:9]).as_matrix(); Rr = Rot.from_quat(od[r, 5:9]).as_matrix()
    Rrel = np.einsum("nji,njk->nik", Ra, Rb); w = Rot.from_matrix(S @ Rrel @ S).as_rotvec() / span          # optical frame
    v = np.einsum("nji,nj->ni", Rr, od[b, 2:5] - od[a, 2:5]) @ S / span
    return w, v

def correct(d, F, Dall, tau0=1.0, rho=0.0, vel=None, H=720.0):
    """-> new feature list: keypoints moved to the keyframe instant. tau0 = image time - pose time (rows), rho = rolling-shutter readout (rows, top to bottom)."""
    w_all, v_all = vel if vel is not None else cam_velocity(d); out = []; Wd, Hd = d["K"][0], d["K"][1]
    for k, f in enumerate(F):
        if f is None or len(f["xy"]) == 0: out.append(f); continue
        fx, fy, cx, cy = d["Kfull"][k] * 0.5; xy = f["xy"].astype(np.float64); tau = tau0 + (xy[:, 1] / H - 0.5) * rho
        ray = np.stack([(xy[:, 0] - cx) / fx, (xy[:, 1] - cy) / fy, np.ones(len(xy))], 1)
        r = ray + np.cross(w_all[k][None, :] * tau[:, None], ray); c = v_all[k][None, :] * tau[:, None]        # ray direction and origin in the keyframe camera
        D = Dall[k]; s = Wd / 960.0; X = None; z = f["X"][:, 2].astype(np.float64); ok = np.ones(len(xy), bool)
        for _ in range(2):
            sc = (z - c[:, 2]) / r[:, 2]; X = c + sc[:, None] * r; u = X[:, 0] / X[:, 2] * fx + cx; v = X[:, 1] / X[:, 2] * fy + cy
            ud, vd = (u + .5) * s - .5, (v + .5) * s - .5; u0, v0 = np.floor(ud).astype(int), np.floor(vd).astype(int); ok = (u0 >= 0) & (v0 >= 0) & (u0 < Wd - 1) & (v0 < Hd - 1)
            u0c, v0c = np.clip(u0, 0, Wd - 2), np.clip(v0, 0, Hd - 2); a, b = ud - u0c, vd - v0c
            q = np.stack([D[v0c, u0c], D[v0c, u0c + 1], D[v0c + 1, u0c], D[v0c + 1, u0c + 1]], 1); zn = q[:, 0] * (1 - a) * (1 - b) + q[:, 1] * a * (1 - b) + q[:, 2] * (1 - a) * b + q[:, 3] * a * b
            ok &= (q > 0.2).all(1) & (q.max(1) - q.min(1) < 0.02 + 0.04 * zn); z = np.where(ok, zn, z)
        sc = (z - c[:, 2]) / r[:, 2]; X = c + sc[:, None] * r; xyc = np.stack([X[:, 0] / X[:, 2] * fx + cx, X[:, 1] / X[:, 2] * fy + cy], 1)
        out.append(dict(xy=xyc[ok].astype(np.float32), X=X[ok].astype(np.float32), des=f["des"][ok], sz=f["sz"][ok]))
    return out
