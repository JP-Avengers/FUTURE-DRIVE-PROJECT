import sys, json, numpy as np, cv2, time
import mir, vtc, vt
job = sys.argv[1]; wi = int(sys.argv[2]); x_lo, x_hi, y_lo, y_hi = [int(a) for a in sys.argv[3:7]]
S = mir.load(job); cam = S["cam"]; walls, planes, th = mir.wall_planes(S)
scene = vtc.Scene(vtc.base_parts(S["G"], ("Visual",)))
dc = {}
def depth_cache(k):
    if k not in dc: dc[k] = vtc.read_depth(cam["depth"][k])
    return dc[k]
p = walls[wi]; g = mir.grid(p, S); mir.surface(p, g, scene); ev = mir.evidence(p, g, cam, depth_cache, range(len(cam["ids"])))
np.set_printoptions(linewidth=250)
sl = (slice(y_lo, y_hi, 2), slice(x_lo, x_hi, 2))
for nm in ("seen", "agree", "through", "nodepth", "occ"):
    print(nm); print(ev[nm][sl][::-1])
print("sup"); print(g["sup"][sl][::-1].astype(int))
print("tback cm"); print(np.round(np.clip(g["tback"][sl][::-1], -9, 9) * 100).astype(int))
print("behind cm"); print(np.round(ev["behind"][sl][::-1] * 100).astype(int))
