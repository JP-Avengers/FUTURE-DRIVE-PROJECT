"""Isaac Sim 에서 방이 어둡게 나올 때: 방 안 천장 밑에 네모 조명을 깐 장면 파일을 하나 더 만듦 (원래 파일은 그대로).
python add_lights.py <export_usd.py 가 만든 폴더> [--intensity=15000] [--step=2.5]
까닭: 웹 보기는 조명 없이 색을 그대로 그리지만 Isaac Sim 은 조명으로 계산한다. 방이 천장 · 벽으로 막혀 있고 안에 조명이 없으면 바깥 조명(돔)은 들어오지 못해 어둡다.
만드는 것: <폴더>/<이름>_scene_lit.usda — 원래 _scene.usda 를 그대로 불러오고(subLayers) /World/Lights 에 네모 조명(아래를 봄, 1 m × 1 m, 천장 15 cm 밑, step 간격) + 돔 조명을 더함.
Isaac Sim 에서 _scene_lit.usda 를 연다. 너무 밝거나 어두우면 /World/Lights 아래 조명의 intensity 를 바꾼다."""
import sys, os, glob
import numpy as np
from pxr import Usd, UsdGeom, UsdLux, Gf, Sdf
d = sys.argv[1]; opt = lambda k, v: float(next((a[len(k) + 3:] for a in sys.argv if a.startswith(f"--{k}=")), v)); INT, STEP = opt("intensity", 15000), opt("step", 2.5)
scene = [f for f in glob.glob(os.path.join(d, "*_scene.usda"))][0]; st0 = Usd.Stage.Open(scene); root = st0.GetDefaultPrim().GetPath()
P = [np.array(UsdGeom.Mesh(p).GetPointsAttr().Get()) for p in st0.Traverse() if p.IsA(UsdGeom.Mesh) and p.GetName() == "Visual"]; P = np.vstack(P); lo, hi = np.percentile(P, 1, axis=0), np.percentile(P, 99, axis=0)
zs = P[P[:, 2] > lo[2] + 1.8, 2]; h, e = np.histogram(zs, bins=np.arange(zs.min(), zs.max() + 0.04, 0.02)); ceil = float(e[np.argmax(h)]) - 0.15      # 천장 = 높은 곳에서 점이 가장 많이 몰린 높이(올라간 천장 조각이 따로 있어도 넓은 쪽). 그 15 cm 밑 — 천장 위에 두면 빛이 막힌다
out = scene.replace("_scene.usda", "_scene_lit.usda"); st = Usd.Stage.CreateNew(out) if not os.path.exists(out) else Usd.Stage.Open(out); st.GetRootLayer().Clear(); st.GetRootLayer().subLayerPaths.append("./" + os.path.basename(scene))
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0); st.SetDefaultPrim(st.OverridePrim(root)); L = root.AppendChild("Lights"); UsdGeom.Scope.Define(st, L); n = 0
for x in np.arange(lo[0] + STEP / 2, hi[0], STEP):
    for y in np.arange(lo[1] + STEP / 2, hi[1], STEP):
        r = UsdLux.RectLight.Define(st, L.AppendChild(f"Ceiling_{n:02d}")); r.CreateIntensityAttr(INT); r.CreateWidthAttr(1.0); r.CreateHeightAttr(1.0); r.CreateColorAttr(Gf.Vec3f(1.0, 0.98, 0.95)); UsdGeom.Xformable(r.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), ceil)); n += 1      # 네모 조명은 -Z(아래)로 비춤
dm = UsdLux.DomeLight.Define(st, L.AppendChild("Dome")); dm.CreateIntensityAttr(500.0)
st.GetRootLayer().Save(); print(f"조명 넣은 장면: {out} · 네모 조명 {n}개(높이 {ceil:.2f} m, intensity {INT:.0f}) + 돔")
