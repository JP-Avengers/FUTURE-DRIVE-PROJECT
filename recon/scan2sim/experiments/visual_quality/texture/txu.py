"""Shared helpers for the texturing test (this folder only)."""
import sys, os, json, time, ctypes, ctypes.wintypes as wt
sys.dont_write_bytecode = True
COMMON = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, COMMON)
import numpy as np, cv2, open3d as o3d
HERE = os.path.dirname(os.path.abspath(__file__)).replace("\\", "/")
HELD = [0, 79, 1032, 1278, 1446, 1650, 1776]
def excluded(n):
    e = np.zeros(n, bool)
    for k in HELD: e[max(0, k - 10):k + 11] = True
    return e
def peak_mb():
    class PMC(ctypes.Structure):
        _fields_ = [("cb", wt.DWORD), ("PageFaultCount", wt.DWORD)] + [(n, ctypes.c_size_t) for n in ("PeakWorkingSetSize", "WorkingSetSize", "QuotaPeakPagedPoolUsage", "QuotaPagedPoolUsage", "QuotaPeakNonPagedPoolUsage", "QuotaNonPagedPoolUsage", "PagefileUsage", "PeakPagefileUsage")]
    c = PMC(); c.cb = ctypes.sizeof(c)
    ctypes.windll.kernel32.GetCurrentProcess.restype = wt.HANDLE
    ctypes.windll.psapi.GetProcessMemoryInfo.argtypes = [wt.HANDLE, ctypes.POINTER(PMC), wt.DWORD]
    ctypes.windll.psapi.GetProcessMemoryInfo(ctypes.windll.kernel32.GetCurrentProcess(), ctypes.byref(c), c.cb)
    return round(c.PeakWorkingSetSize / 2**20)
def sharpness(d):
    """per keyframe 0.15..1: low when the camera turned or moved fast (same rule as the frozen method A)"""
    od = d["odometry"]; q = od[:, 5:9]; dt = np.maximum(np.diff(od[:, 0]), 1e-4)
    ang = 2 * np.arccos(np.abs((q[1:] * q[:-1]).sum(1)).clip(0, 1)) / dt; lin = np.linalg.norm(np.diff(od[:, 2:5], axis=0), axis=1) / dt
    ang = np.r_[ang, ang[-1]]; lin = np.r_[lin, lin[-1]]; r = d["row"]
    return (1.0 / (1.0 + (ang[r] / 0.35) ** 2 + (lin[r] / 1.2) ** 2)).clip(0.15, 1).astype(np.float32)
def select_frames(d, P, V, N, n_frames, allowed, n_pts=60000, seed=0, max_d=4.0, log=print):
    """greedy coverage: pick the keyframe that improves the best-view quality of the most surface samples.
    quality = sharpness * cos(angle to surface normal) / max(distance,1)^2 ; visibility by the keyframe's own depth map"""
    rng = np.random.default_rng(seed); idx = rng.permutation(len(V))[:n_pts]; X = V[idx].astype(np.float32); Nn = N[idx].astype(np.float32)
    w, h, fx, fy, cx, cy = d["K"]; sh = sharpness(d); cand = np.nonzero(allowed)[0]; vis = []
    for k in cand:
        R, t = P[k][:3, :3].astype(np.float32), P[k][:3, 3].astype(np.float32); Xc = (X - t) @ R; z = Xc[:, 2]; ok = (z > 0.3) & (z < max_d)
        uu = np.round(Xc[:, 0] / np.maximum(z, 1e-3) * fx + cx).astype(int); vv = np.round(Xc[:, 1] / np.maximum(z, 1e-3) * fy + cy).astype(int)
        ok &= (uu >= 6) & (uu < w - 6) & (vv >= 6) & (vv < h - 6); i = np.nonzero(ok)[0]
        dd = cv2.imread(d["fr"]["depth"][k], cv2.IMREAD_UNCHANGED)[vv[i], uu[i]].astype(np.float32) / 1000
        i = i[(dd > 0.3) & (np.abs(dd - z[i]) < 0.06)]
        dirv = (t - X[i]); dist = np.linalg.norm(dirv, axis=1); cosv = np.abs((dirv * Nn[i]).sum(1)) / np.maximum(dist, 1e-6)
        q = sh[k] * cosv / np.maximum(dist, 1.0) ** 2; m = cosv > 0.25
        vis.append((i[m], q[m].astype(np.float32)))
    best = np.zeros(len(X), np.float32); picked = []; alive = np.ones(len(cand), bool)
    gains = np.array([np.maximum(q - best[i], 0).sum() for i, q in vis])
    while len(picked) < n_frames:                                    # lazy greedy
        j = int(np.argmax(np.where(alive, gains, -1)))
        if gains[j] <= 0: break
        i, q = vis[j]; g = float(np.maximum(q - best[i], 0).sum())
        if g < 0.999 * np.max(np.where(alive & (np.arange(len(cand)) != j), gains, -1)) and g < gains[j] - 1e-9:
            gains[j] = g; continue
        best[i] = np.maximum(best[i], q); picked.append(int(cand[j])); alive[j] = False; gains[j] = 0
    log(f"   frames {len(picked)} of {len(cand)} allowed; surface samples covered {100 * (best > 0).mean():.1f}%")
    return sorted(picked)
def write_usd(path, V, F, uv_corner, tex_file):
    """UV-mapped mesh + texture image as a USD file (UsdPreviewSurface). uv_corner: (F,3,2), v up"""
    from pxr import Usd, UsdGeom, UsdShade, Sdf, Gf, Vt
    st = Usd.Stage.CreateNew(path); UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0)
    m = UsdGeom.Mesh.Define(st, "/Room/Visual"); m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(V, np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(F), 3, np.int32))); m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.ascontiguousarray(F, np.int32).ravel()))
    m.CreateSubdivisionSchemeAttr("none"); m.CreateDoubleSidedAttr(True)
    pv = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying); pv.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(uv_corner.reshape(-1, 2), np.float32)))
    mat = UsdShade.Material.Define(st, "/Room/Mat"); sh = UsdShade.Shader.Define(st, "/Room/Mat/Surf"); sh.CreateIdAttr("UsdPreviewSurface"); sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
    rd = UsdShade.Shader.Define(st, "/Room/Mat/st"); rd.CreateIdAttr("UsdPrimvarReader_float2"); rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tx = UsdShade.Shader.Define(st, "/Room/Mat/tex"); tx.CreateIdAttr("UsdUVTexture"); tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(tex_file); tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), "result"); tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(), "rgb"); mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat); st.SetDefaultPrim(st.GetPrimAtPath("/Room")); st.GetRootLayer().Save(); return path
