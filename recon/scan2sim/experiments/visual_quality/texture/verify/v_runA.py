"""verifier: re-run the frozen method A with the same hiding rule as run_A.py, and LOG which keyframes it reads from the video / the small keyframe folder"""
import sys, os, json, time
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vt, cv2, numpy as np
HELD = [int(x) for x in next((a[5:] for a in sys.argv if a.startswith("held=")), "0,79,1032,1278,1446,1650,1776").split(",")]
excl = set(k + j for k in HELD for j in range(-10, 11)); _o = vt.view_pass
vt.view_pass = lambda p, ch, cam, vids, dc, *a, **kw: _o(p, ch, cam, [k for k in vids if k not in excl], dc, *a, **kw)
LOG = dict(video_rows=[], small=[]); _rf = vt.read_frames
def rf(video, rows, *a, **kw): LOG["video_rows"] += [int(r) for r in rows]; return _rf(video, rows, *a, **kw)
vt.read_frames = rf
_im = cv2.imread
def im(p, *a, **kw):
    if "rgb" in p.replace("\\", "/").split("/")[-2:][0]: LOG["small"].append(os.path.basename(p))
    return _im(p, *a, **kw)
vt.cv2.imread = im
t0 = time.time(); r = vt.run(sys.argv[1], sys.argv[2], log=lambda s: None); r = {k: v for k, v in r.items() if k != "sheets"}; r["wall_s"] = round(time.time() - t0, 1)
cam = vt.vtc.cameras(sys.argv[1]); row2k = {}
for k, rr in enumerate(cam["row"]): row2k.setdefault(int(rr), k)
ks = sorted(set(row2k[x] for x in LOG["video_rows"])); bad = [k for k in ks if k in excl]
ids = [os.path.basename(p) for p in cam["color"]]; sm = sorted(set(ids.index(s) for s in set(LOG["small"]) if s in ids)); bads = [k for k in sm if k in excl]
r.update(video_keyframes=len(ks), video_keyframes_in_hidden_band=bad, small_keyframes=len(sm), small_keyframes_in_hidden_band=bads)
json.dump(dict(r, ks=ks, small=sm), open(os.path.join(sys.argv[2], "v_runA.json"), "w"), indent=1, ensure_ascii=False); print(json.dumps(r, ensure_ascii=False))
