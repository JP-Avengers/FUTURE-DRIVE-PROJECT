"""화질 단계의 결과(vt 출력)를 Isaac Sim 에서 열 수 있는 USD 로 내보냄: 엔진이 만든 USD 를 복사해 보이는 메쉬만 바꿈.
python export_usd.py <작업> <vt 출력> <새 폴더> [--tex=4096]
 - Visual: 지운 면을 뺌 (정점 색 그대로) · 판(sheet): 사진 텍스쳐 붙은 면(UsdPreviewSurface) · 덧붙인 것(extra) · 배경막: 정점 색 면
 - Collision · Boundary(충돌) 와 좌표 · 단위는 엔진 것 그대로 — 로봇이 부딪히는 모양은 바뀌지 않는다.
결과: <새 폴더>/<엔진과 같은 이름>_mesh.usdc + _scene.usda(있으면 복사) + textures/*.jpg. Isaac Sim 에서 _scene.usda (없으면 _mesh.usdc) 를 연다."""
import sys, os, glob, shutil
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, vtc
from PIL import Image
from pxr import Usd, UsdGeom, UsdShade, Sdf, Gf, Vt
job, out, dst = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; TEX = int(next((a[6:] for a in sys.argv if a.startswith("--tex=")), 4096))
src = vtc.usd_path(job); os.makedirs(os.path.join(dst, "textures"), exist_ok=True); new = os.path.join(dst, os.path.basename(src)); Usd.Stage.Open(src).Export(new)
for f_ in glob.glob(os.path.join(os.path.dirname(src), "*.usda")): shutil.copy(f_, dst)
st = Usd.Stage.Open(new); root = st.GetDefaultPrim().GetPath(); drop = np.load(os.path.join(out, "visual_drop.npy"))
vis = UsdGeom.Mesh(st.GetPrimAtPath(root.AppendChild("Visual"))); F = np.array(vis.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)[~drop]
vis.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(F.ravel().astype(np.int32))); vis.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(len(F), 3, np.int32))); vis.GetDoubleSidedAttr().Set(True)
if os.path.exists(os.path.join(out, "visual_colors.npy")):                         # 색 맞춘 정점 색 (boards/vt_color.py) — displayColor 는 선형
    UsdGeom.PrimvarsAPI(vis.GetPrim()).CreatePrimvar("displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.vertex).Set(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(vtc.srgb2lin(np.clip(np.load(os.path.join(out, "visual_colors.npy")), 0, 1)), np.float32)))
def mesh(name, v, f):
    m = UsdGeom.Mesh.Define(st, root.AppendChild(name)); m.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(v, np.float32))); m.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(np.ascontiguousarray(f, np.int32).ravel()))
    m.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(len(f), 3, np.int32))); m.GetSubdivisionSchemeAttr().Set("none"); m.GetDoubleSidedAttr().Set(True); return m
def colored(name, v, f, c):                                      # 정점 색 (USD 의 displayColor 는 선형)
    if len(f) == 0: return
    m = mesh(name, v, f); pv = UsdGeom.PrimvarsAPI(m.GetPrim()).CreatePrimvar("displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.vertex); pv.Set(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(vtc.srgb2lin(np.clip(c, 0, 1)), np.float32)))
bp = os.path.join(out, "backdrop.npz")
if os.path.exists(bp): b = np.load(bp); colored("Backdrop", b["v"], b["f"], b["c"])
for p in sorted(glob.glob(os.path.join(out, "extra_*.npz"))): e = np.load(p); colored("Extra_" + os.path.basename(p)[6:9], e["v"], e["f"], e["c"])
looks = root.AppendChild("Looks"); UsdGeom.Scope.Define(st, looks); n = 0
for p in sorted(glob.glob(os.path.join(out, "sheet_*.npz"))):
    s = np.load(p); k = os.path.basename(p)[6:9]
    if len(s["f"]) == 0: continue                                                     # 비운 판
    im = Image.open(p[:-4] + ".jpg").convert("RGB")
    if max(im.size) > TEX: q = TEX / max(im.size); im = im.resize((max(1, int(im.size[0] * q)), max(1, int(im.size[1] * q))), Image.LANCZOS)
    im.save(os.path.join(dst, "textures", f"sheet_{k}.jpg"), quality=92)
    m = mesh("Sheet_" + k, s["v"], s["f"]); pv = UsdGeom.PrimvarsAPI(m.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex); pv.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(s["uv"], np.float32)))
    mp = looks.AppendChild("M_" + k); mat = UsdShade.Material.Define(st, mp); sh = UsdShade.Shader.Define(st, mp.AppendChild("Surface")); sh.CreateIdAttr("UsdPreviewSurface"); sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0); sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    rd = UsdShade.Shader.Define(st, mp.AppendChild("St")); rd.CreateIdAttr("UsdPrimvarReader_float2"); rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tx = UsdShade.Shader.Define(st, mp.AppendChild("Tex")); tx.CreateIdAttr("UsdUVTexture"); tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(f"./textures/sheet_{k}.jpg")); tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    tx.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp"); tx.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp"); tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), "result")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(), "rgb"); mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface"); UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat); n += 1
st.GetRootLayer().Save(); mb = sum(os.path.getsize(os.path.join(r, f_)) for r, _, fs in os.walk(dst) for f_ in fs) / 1e6
print(f"USD: {new} · 판 {n}장 · Visual 면 {len(F)} · 폴더 {mb:.0f} MB")
