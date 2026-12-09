"""3D 보기(view3d.html)에서 실제 사진과 견주도록 사진 · 찍은 자리를 내보냄.
python photos_for_view3d.py <사진 폴더(.jpg + .cam, texrecon_run.py prep 의 views)> <view3d 폴더> <이름> [--every=6] [--w=1280]
→ <view3d 폴더>/<이름>/kf_XXXX.jpg + <이름>.json. 보기: view3d.html?f=...&photos=<이름>.json
.cam 은 MVE 형식(세계 → 카메라 t · R, 초점 거리는 긴 변으로 나눔). 씬은 Z 가 위, GLB 는 Y 가 위: (x, y, z) → (x, z, −y) — export_glb.py 와 같음.
사람이 찍힌 키프레임은 prep 이 이미 뺐음. 사진은 저장소에 넣지 않는다(공개 저장소)."""
import sys, os, glob, json
import numpy as np, cv2
a = [x for x in sys.argv[1:] if not x.startswith("--")]; src, dst, name = a[:3]
EV = int(next((x[8:] for x in sys.argv if x.startswith("--every=")), 6)); W = int(next((x[4:] for x in sys.argv if x.startswith("--w=")), 1280))
R = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float); os.makedirs(os.path.join(dst, name), exist_ok=True); out = []
cams = sorted(glob.glob(os.path.join(src, "*.cam")))
for p in cams[::EV]:
    l = open(p).read().split(); t = np.array(l[:3], float); Rw = np.array(l[3:12], float).reshape(3, 3); fl, pa, ppx, ppy = float(l[12]), float(l[15]), float(l[16]), float(l[17])
    im = cv2.imread(p[:-4] + ".jpg"); h, w = im.shape[:2]; Rc = Rw.T; c = -Rc @ t
    pos, fwd, up = R @ c, R @ Rc[:, 2], R @ -Rc[:, 1]                                  # 광학(x 오른쪽 · y 아래 · z 앞) → three.js 카메라(앞 · 위)
    k = W / w; cv2.imwrite(os.path.join(dst, name, os.path.basename(p)[:-4] + ".jpg"), cv2.resize(im, (W, int(h * k)), interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 85])
    fy = fl * max(w, h) * pa
    out.append(dict(file=f"{name}/{os.path.basename(p)[:-4]}.jpg", id=os.path.basename(p)[3:-4], pos=pos.round(4).tolist(), fwd=fwd.round(5).tolist(), up=up.round(5).tolist(), vfov=round(float(np.degrees(2 * np.arctan(h / 2 / fy))), 3), aspect=round(w / h, 4), cx=round(ppx, 4), cy=round(ppy, 4)))
json.dump(dict(photos=out), open(os.path.join(dst, name + ".json"), "w", encoding="utf-8"), ensure_ascii=False)
print(json.dumps(dict(photos=len(out), json=os.path.join(dst, name + ".json"))))
