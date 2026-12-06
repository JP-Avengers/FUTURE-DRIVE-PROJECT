import sys, os, json, numpy as np, open3d as o3d, cv2, vtc, vt
job, plys, png = sys.argv[1], sys.argv[2].split(","), sys.argv[3]; ks = [int(a) for a in sys.argv[4:] if not a.startswith("--")]
names = next((a[9:].split(",") for a in sys.argv if a.startswith("--labels=")), None)
G = vtc.read_prims(vtc.usd_path(job)); cam = vtc.cameras(job)
T = np.array(json.load(open(os.path.join(job, "build", "transform.json"), encoding="utf-8"))["T_input_to_scene"])
scs = [("current engine (all 12 min)", vtc.Scene(vtc.base_parts(G, ("Visual",))))]
for n_, p in enumerate(plys):
    m = o3d.io.read_triangle_mesh(p); v = np.asarray(m.vertices) @ T[:3, :3].T + T[:3, 3]
    scs.append((names[n_] if names else os.path.basename(os.path.dirname(p)), vtc.Scene([(v.astype(np.float32), np.asarray(m.triangles), np.asarray(m.vertex_colors).astype(np.float32), None, -1)])))
fr = vt.read_frames(cam["video"], [cam["row"][k] for k in ks]); W, H = 900, 675; rows = []
def label(img, s):
    img = img.copy(); cv2.rectangle(img, (0, 0), (10 + 13 * len(s), 26), (0, 0, 0), -1); cv2.putText(img, s, (6, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA); return img
for k in ks:
    row = [label(cv2.resize(fr[int(cam["row"][k])], (W, H), interpolation=cv2.INTER_AREA), f"photo #{k}")]
    for name, sc in scs: row.append(label(sc.view(cam["T"][k], cam["K"], (W, H))[0], name))
    rows.append(np.hstack(row))
cv2.imwrite(png, np.vstack(rows)[:, :, ::-1])
