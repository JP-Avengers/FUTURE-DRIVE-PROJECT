"""화질 단계의 결과(vt 출력)를 마우스로 돌려 볼 수 있는 GLB 하나로 내보냄 (보기 전용 — 엔진의 묶음 · USD 와는 따로).
python export_glb.py <작업> <vt 출력> <결과.glb> [--tex=4096]
담는 것: 원래 메쉬(지운 면 제외, 정점 색) · 바닥 메움 · 배경막 · 판마다 텍스쳐 붙은 면. 씬은 Z 가 위 → GLB 는 Y 가 위로 돌려 씀.
보는 법: view3d.html 과 같은 폴더에 두고 `python -m http.server` 로 연 뒤 브라우저에서 view3d.html?f=<결과.glb>"""
import sys, os, glob, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, trimesh, vtc
from PIL import Image
job, out, dst = [a for a in sys.argv[1:] if not a.startswith("--")][:3]; TEX = int(next((a[6:] for a in sys.argv if a.startswith("--tex=")), 4096))
G = vtc.read_prims(vtc.usd_path(job)); V, F, C = G["Visual"]; drop = np.load(os.path.join(out, "visual_drop.npy")); sc = trimesh.Scene()
if os.path.exists(os.path.join(out, "visual_points.npy")): V = np.load(os.path.join(out, "visual_points.npy"))        # 평면에 붙인 정점 (boards/vt_snap.py)
R = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)                      # (x, y, z) → (x, z, −y): Z 위 → Y 위
def colored(v, f, c, name):
    if len(f) == 0: return
    used = np.unique(f); remap = np.full(len(v), -1); remap[used] = np.arange(len(used)); lin = vtc.srgb2lin(np.clip(c[used], 0, 1))      # glTF 의 정점 색은 선형
    m = trimesh.Trimesh(v[used] @ R.T, remap[f], vertex_colors=np.c_[(lin * 255).astype(np.uint8), np.full(len(used), 255, np.uint8)], process=False); sc.add_geometry(m, geom_name=name)
if os.path.exists(os.path.join(out, "visual_colors.npy")): C = np.load(os.path.join(out, "visual_colors.npy"))        # 색 맞춘 정점 색 (boards/vt_color.py)
colored(V, F[~drop], C, "Visual")
for n in ("FloorFill", "FloorPatch"):
    if n in G and G[n][2] is not None: colored(G[n][0], G[n][1], G[n][2], n)
bp = os.path.join(out, "backdrop.npz")
if os.path.exists(bp): b = np.load(bp); colored(b["v"], b["f"], b["c"], "Backdrop")
for p in sorted(glob.glob(os.path.join(out, "sheet_*.npz"))):
    s = np.load(p)
    if len(s["f"]) == 0: continue                                                     # 비운 판(vt_photobake 가 같은 층 천장을 새 판으로 바꿈)
    im = Image.open(p[:-4] + ".jpg").convert("RGB")
    if max(im.size) > TEX: k = TEX / max(im.size); im = im.resize((max(1, int(im.size[0] * k)), max(1, int(im.size[1] * k))), Image.LANCZOS)
    im.format = "JPEG"                                                                # trimesh 는 format 이 JPEG 일 때만 JPEG 로 담고 나머지는 PNG — texrecon 텍스쳐 90 장이 PNG 로 284 MB 가 됐다
    mat = trimesh.visual.material.PBRMaterial(baseColorTexture=im, doubleSided=True, metallicFactor=0.0, roughnessFactor=1.0)
    m = trimesh.Trimesh(s["v"].astype(np.float64) @ R.T, s["f"], visual=trimesh.visual.TextureVisuals(uv=s["uv"].astype(np.float64), material=mat), process=False); sc.add_geometry(m, geom_name=os.path.basename(p)[:-4])
for p in sorted(glob.glob(os.path.join(out, "extra_*.npz"))): e = np.load(p); colored(e["v"], e["f"], e["c"], os.path.basename(p)[:-4])
cam = vtc.cameras(job); Cc = cam["T"][:, :3, 3]; mid = np.median(Cc, 0); k = int(np.argmin(np.linalg.norm(Cc[:, :2] - mid[:2], axis=1)))        # 시작 시점: 촬영자가 다닌 자리들의 가운데(= 방 가운데쯤)에서, 거기를 지날 때 보던 쪽으로
fw = cam["T"][k][:3, 2] * [1, 1, 0]; fw /= np.linalg.norm(fw) + 1e-9; eye = np.r_[mid[:2], Cc[k, 2]] @ R.T; look = (np.r_[mid[:2], Cc[k, 2] - 0.3] + 2.0 * fw) @ R.T
start = ",".join(f"{x:.2f}" for x in np.r_[eye, look])
sc.export(dst); print(json.dumps(dict(start=start, glb=dst, mb=round(os.path.getsize(dst) / 1e6, 1), parts=len(sc.geometry), visual_faces=int((~drop).sum())), ensure_ascii=False))
