"""Apply a finished vt.py spike run to a COPY of a scan2sim job's bundle USD.

    python vt_usd.py <job folder> <vt out folder> <dest folder>

- copies <job>/bundle/usd/*  ->  <dest>/usd/   (fresh copy every run -> idempotent)
- opens the copied *_mesh.usdc, under the same root prim as "Visual":
    (a) Visual: drops faces flagged in <out>/visual_drop.npy (points / displayColor / normals untouched)
    (b) Backdrop: backdrop.npz (v, f, c = sRGB 0..1 per vertex -> linear displayColor), double sided
    (c) Sheet_NNN: sheet_NNN.npz (v, f, uv) + sheet_NNN.jpg -> st primvar + UsdPreviewSurface material
        under <root>/Looks/Sheet_NNNMat, texture copied to <dest>/usd/textures/
Also removes any pre-existing Backdrop / Sheet_* / Looks/Sheet_*Mat first (in case the job USD already had them).
"""
import glob
import os
import shutil
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..")))
from pxr import Sdf, Usd, UsdGeom, UsdShade, Vt   # noqa: E402
from pipeline.usd_utils import add_mesh           # noqa: E402  (repo helper, read-only import)
import open3d as o3d                              # noqa: E402


def _o3d(v, f, col=None):
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.asarray(v, np.float64)),
                                  o3d.utility.Vector3iVector(np.asarray(f, np.int32)))
    if col is not None:
        m.vertex_colors = o3d.utility.Vector3dVector(np.clip(np.asarray(col, np.float64), 0, 1))
    m.compute_vertex_normals()
    return m


def _sheet_material(stage, prim, mat_path, tex_rel):
    """Same shader layout as usd_utils.add_texture_material (region/uv branch): ReadST -> ColorTex -> diffuseColor."""
    mat = UsdShade.Material.Define(stage, mat_path)
    surf = UsdShade.Shader.Define(stage, f"{mat_path}/Surface")
    surf.CreateIdAttr("UsdPreviewSurface")
    surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
    mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
    r = UsdShade.Shader.Define(stage, f"{mat_path}/ReadST")
    r.CreateIdAttr("UsdPrimvarReader_float2")
    r.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    st_out = r.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    t = UsdShade.Shader.Define(stage, f"{mat_path}/ColorTex")
    t.CreateIdAttr("UsdUVTexture")
    t.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(tex_rel)
    t.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_out)
    t.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    t.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
    t.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
    surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        t.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(mat)
    return mat


def apply(job, out, dest):
    src_usd = os.path.join(job, "bundle", "usd")
    dst_usd = os.path.join(dest, "usd")
    if os.path.isdir(dst_usd):
        for p in glob.glob(os.path.join(dst_usd, "*_mesh.usdc")):
            layer = Sdf.Layer.Find(p)
            if layer:
                layer.Reload(force=True)
        shutil.rmtree(dst_usd)
    shutil.copytree(src_usd, dst_usd)
    mesh_path = glob.glob(os.path.join(dst_usd, "*_mesh.usdc"))[0]
    os.makedirs(os.path.join(dst_usd, "textures"), exist_ok=True)

    stage = Usd.Stage.Open(mesh_path)
    vis = next(p for p in stage.Traverse() if p.GetName() == "Visual" and p.IsA(UsdGeom.Mesh))
    root = str(vis.GetPath().GetParentPath())

    # clean previous results (if the job USD already contained some)
    for p in list(stage.Traverse()):
        n = p.GetName()
        if p.GetPath().GetParentPath() == Sdf.Path(root) and (n == "Backdrop" or n.startswith("Sheet_")):
            stage.RemovePrim(p.GetPath())
        elif p.GetPath().GetParentPath() == Sdf.Path(root + "/Looks") and n.startswith("Sheet_"):
            stage.RemovePrim(p.GetPath())

    # (a) Visual faces
    m = UsdGeom.Mesh(vis)
    counts = np.asarray(m.GetFaceVertexCountsAttr().Get())
    idx = np.asarray(m.GetFaceVertexIndicesAttr().Get())
    drop = np.load(os.path.join(out, "visual_drop.npy")).astype(bool)
    assert (counts == 3).all() and len(counts) == len(drop), \
        f"Visual faces {len(counts)} (all tri: {(counts == 3).all()}) != visual_drop {len(drop)} (already applied?)"
    keep = ~drop
    f = idx.reshape(-1, 3)[keep]
    m.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(len(f), 3, np.int32)))
    m.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(np.ascontiguousarray(f.ravel(), dtype=np.int32)))
    info = dict(visual_faces_before=int(len(counts)), visual_faces_after=int(len(f)), dropped=int(drop.sum()))

    # (b) Backdrop
    bd = np.load(os.path.join(out, "backdrop.npz"))
    add_mesh(stage, f"{root}/Backdrop", _o3d(bd["v"], bd["f"], bd["c"]), with_color=True,
             double_sided=True, linear_color=True)
    info["backdrop"] = (int(len(bd["v"])), int(len(bd["f"])))

    # (c) sheets
    sheets = sorted(glob.glob(os.path.join(out, "sheet_*.npz")))
    for npz in sheets:
        base = os.path.splitext(os.path.basename(npz))[0]            # sheet_000
        name = "S" + base[1:]                                        # Sheet_000
        jpg = os.path.join(out, base + ".jpg")
        d = np.load(npz)
        prim = add_mesh(stage, f"{root}/{name}", _o3d(d["v"], d["f"]), with_color=False, double_sided=True)
        UsdGeom.PrimvarsAPI(prim).CreatePrimvar(
            "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
            Vt.Vec2fArray.FromNumpy(np.asarray(d["uv"], np.float32)))
        shutil.copyfile(jpg, os.path.join(dst_usd, "textures", base + ".jpg"))
        _sheet_material(stage, prim, f"{root}/Looks/{name}Mat", f"./textures/{base}.jpg")
    info["sheets"] = len(sheets)

    stage.GetRootLayer().Save()
    return mesh_path, info


def main():
    job, out, dest = sys.argv[1:4]
    mesh_path, info = apply(job, out, dest)
    print("wrote", mesh_path, info)


if __name__ == "__main__":
    main()
