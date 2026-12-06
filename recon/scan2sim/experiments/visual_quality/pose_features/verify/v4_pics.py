import sys, os
import numpy as np, cv2
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")); import s2c
R = r"<SCRATCH>/vt2/pose_features"
which = sys.argv[1]; ks = [int(x) for x in sys.argv[2].split(",")]; png = sys.argv[3]
job = s2c.LAB if which == "lab" else s2c.CORRIDOR
d = s2c.load(job); Pn = np.load(os.path.join(R, "out_lab" if which == "lab" else "out_corridor", "poses.npy"))
s2c.compare(d, [("baseline (engine mesh)", d["mesh"], d["P_fix"]), ("pose_features (rebuilt by verifier)", f"build_{which}_new/mesh_raw.ply", Pn)], ks, png)
im = cv2.imread(png); 
for i, k in enumerate(ks): cv2.imwrite(png.replace(".png", f"_{k}.jpg"), im[i * 600:(i + 1) * 600], [cv2.IMWRITE_JPEG_QUALITY, 92])
