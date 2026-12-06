"""proof that a result converts to USD (UV + texture image).  python export_usd.py B <B_dir>/<name> <out.usda>   |   python export_usd.py A <A_dir> <out.usda>"""
import sys, os, glob, shutil, numpy as np
import txu
from pxr import Usd, UsdGeom, UsdShade, Sdf, Vt
kind, src, out = sys.argv[1:4]; os.makedirs(os.path.dirname(out), exist_ok=True)
if kind == "B":
    z = np.load(os.path.join(os.path.dirname(src.rstrip("/")), "mesh_uv.npz")); shutil.copy(os.path.join(src, "albedo.jpg"), os.path.join(os.path.dirname(out), "albedo.jpg"))
    txu.write_usd(out, z["V"], z["F"], z["uv"], "./albedo.jpg")
else:
    st = Usd.Stage.CreateNew(out); UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0); UsdGeom.Xform.Define(st, "/Room")
    for p in sorted(glob.glob(os.path.join(src, "sheet_*.npz"))):
        n = os.path.basename(p)[:-4]; s = np.load(p); shutil.copy(p[:-4] + ".jpg", os.path.join(os.path.dirname(out), n + ".jpg"))
        m = UsdGeom.Mesh.Define(st, f"/Room/{n}"); m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(s["v"], np.float32))); m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(s["f"]), 3, np.int32)))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.ascontiguousarray(s["f"], np.int32).ravel())); m.CreateSubdivisionSchemeAttr("none")
        UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(s["uv"], np.float32)))
        mat = UsdShade.Material.Define(st, f"/Room/Mat_{n}"); sh = UsdShade.Shader.Define(st, f"/Room/Mat_{n}/Surf"); sh.CreateIdAttr("UsdPreviewSurface"); sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
        rd = UsdShade.Shader.Define(st, f"/Room/Mat_{n}/st"); rd.CreateIdAttr("UsdPrimvarReader_float2"); rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tx = UsdShade.Shader.Define(st, f"/Room/Mat_{n}/tex"); tx.CreateIdAttr("UsdUVTexture"); tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(f"./{n}.jpg"); tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), "result"); tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(), "rgb"); mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface"); UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
    st.SetDefaultPrim(st.GetPrimAtPath("/Room")); st.GetRootLayer().Save()
st = Usd.Stage.Open(out); n = t = 0; miss = 0
for p in st.Traverse():
    if p.IsA(UsdGeom.Mesh):
        n += 1; pv = UsdGeom.PrimvarsAPI(p).GetPrimvar("st"); t += len(UsdGeom.Mesh(p).GetFaceVertexCountsAttr().Get()); assert pv and len(pv.Get()) > 0
    if p.IsA(UsdShade.Shader) and UsdShade.Shader(p).GetIdAttr().Get() == "UsdUVTexture":
        f = UsdShade.Shader(p).GetInput("file").Get().path; miss += not os.path.exists(os.path.join(os.path.dirname(out), f))
print(dict(usd=out, meshes=n, triangles=t, missing_textures=int(miss), usd_bytes=os.path.getsize(out)))
