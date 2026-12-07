"""Isaac Sim 에서 방이 어둡거나 얼룩지게 나올 때: 조명을 넣은 장면 파일을 하나 더 만듦 (원래 파일은 그대로).
python add_lights.py <export_usd.py 가 만든 폴더> [--mode=flat|ceiling] [--intensity=1000]
까닭: 웹 보기는 조명 없이 색을 그대로 그리지만 Isaac Sim 은 조명으로 계산한다. 방이 천장 · 벽으로 막혀 있어 바깥 조명(돔)은 들어오지 못하고, 안에 조명을 달면 가까운 곳만 밝고 그늘이 진다.
 flat (기본): 어디나 고르게 — 돔 조명(사방에서 같은 빛) 하나 + 보이는 메쉬 모두에 '그림자를 만들지 않음'(primvars:doNotCastShadows). 천장 · 벽이 빛을 막지 않으므로 모든 면이 같은 밝기로, 웹 보기처럼 색 그대로 보인다.
 ceiling: 천장 15 cm 밑에 네모 조명을 2.5 m 간격으로 (진짜 방처럼 그늘이 짐 — 사용자가 "윤곽만 밝고 가운데는 어둡다"고 한 방식).
만드는 것: <폴더>/<이름>_scene_lit.usda — 원래 _scene.usda 를 그대로 불러오고(subLayers) 조명과 설정만 더함. Isaac Sim 에서 이 파일을 연다. 밝기는 /World/Lights 의 intensity 로 조절."""
import sys, os, glob
import numpy as np
from pxr import Usd, UsdGeom, UsdLux, Gf, Sdf
d = sys.argv[1]; opt = lambda k, v: next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v); MODE = opt("mode", "flat"); INT = float(opt("intensity", 1000 if MODE == "flat" else 15000)); STEP = 2.5
scene = [f for f in glob.glob(os.path.join(d, "*_scene.usda"))][0]; st0 = Usd.Stage.Open(scene); root = st0.GetDefaultPrim().GetPath()
meshes = [p for p in st0.Traverse() if p.IsA(UsdGeom.Mesh)]; vis = [p for p in meshes if "PhysicsCollisionAPI" not in p.GetAppliedSchemas()]
out = scene.replace("_scene.usda", "_scene_lit.usda"); lay = Sdf.Layer.FindOrOpen(out) or Sdf.Layer.CreateNew(out); lay.Clear(); st = Usd.Stage.Open(lay); lay.subLayerPaths.append("./" + os.path.basename(scene))
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0); st.SetDefaultPrim(st.OverridePrim(root)); L = root.AppendChild("Lights"); UsdGeom.Scope.Define(st, L); n = 0
if MODE == "flat":
    for p in vis: UsdGeom.PrimvarsAPI(st.OverridePrim(p.GetPath())).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
    dm = UsdLux.DomeLight.Define(st, L.AppendChild("Dome")); dm.CreateIntensityAttr(INT); dm.CreateColorAttr(Gf.Vec3f(1, 1, 1))
    # 렌더 설정(있으면 읽힘): 고른 바탕빛을 조금 더함
    lay.customLayerData = dict(lay.customLayerData, renderSettings={"rtx:sceneDb:ambientLightIntensity": 1.0, "rtx:sceneDb:ambientLightColor": Gf.Vec3f(1, 1, 1)})
else:
    P = np.vstack([np.array(UsdGeom.Mesh(p).GetPointsAttr().Get()) for p in meshes if p.GetName() == "Visual"]); lo, hi = np.percentile(P, 1, axis=0), np.percentile(P, 99, axis=0)
    zs = P[P[:, 2] > lo[2] + 1.8, 2]; h, e = np.histogram(zs, bins=np.arange(zs.min(), zs.max() + 0.04, 0.02)); ceil = float(e[np.argmax(h)]) - 0.15      # 천장 = 높은 곳에서 점이 가장 많이 몰린 높이. 그 15 cm 밑 — 천장 위에 두면 빛이 막힌다
    for x in np.arange(lo[0] + STEP / 2, hi[0], STEP):
        for y in np.arange(lo[1] + STEP / 2, hi[1], STEP):
            r = UsdLux.RectLight.Define(st, L.AppendChild(f"Ceiling_{n:02d}")); r.CreateIntensityAttr(INT); r.CreateWidthAttr(1.0); r.CreateHeightAttr(1.0); UsdGeom.Xformable(r.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), ceil)); n += 1      # 네모 조명은 -Z(아래)로 비춤
    UsdLux.DomeLight.Define(st, L.AppendChild("Dome")).CreateIntensityAttr(500.0)
lay.Save(); print(f"조명 넣은 장면({MODE}): {out} · " + (f"돔 조명 intensity {INT:.0f} · 그림자 안 만들게 한 메쉬 {len(vis)}개" if MODE == "flat" else f"네모 조명 {n}개 + 돔"))
