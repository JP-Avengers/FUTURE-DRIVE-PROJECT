"""independent check (own code, scene coordinates): mirror evidence in the keyframes + what was removed"""
import sys, os, json, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import vtc, open3d as o3d
M = r"<SCRATCH>/vt2/mirror"; LAB = r"<SCRATCH>/lab/base"
G = vtc.read_prims(vtc.usd_path(LAB)); cam = vtc.cameras(LAB); V, F, C = G["Visual"]; N = len(cam["ids"]); w, h, fx, fy, cx, cy = cam["K"]
print("prims", {k: (len(v[0]), len(v[1])) for k, v in G.items()})
s = np.load(M + "/out_lab/sheet_000.npz")["v"].astype(np.float64); drop = np.load(M + "/out_lab/visual_drop.npy")
e1 = s[1] - s[0]; W_ = np.linalg.norm(e1); e1 /= W_; e2 = s[3] - s[0]; H_ = np.linalg.norm(e2); e2 /= H_; n = np.cross(e1, e2); n /= np.linalg.norm(n)
cams = cam["T"][:, :3, 3]; side = (cams - s[0]) @ n
if np.median(side) < 0: n = -n; side = -side
print("patch size", round(W_, 3), round(H_, 3), "normal", np.round(n, 3), "cameras in front/behind the wall plane:", int((side > 0).sum()), int((side <= 0).sum()), "min side", round(float(side.min()), 2))
# inner mirror glass: patch minus 3 cm photo edge minus 4 cm safety
mg = 0.07; a, b = np.meshgrid(np.linspace(mg, W_ - mg, 14), np.linspace(mg, H_ - mg, 20)); P = s[0] - 0.010 * n + a.reshape(-1, 1) * e1 + b.reshape(-1, 1) * e2      # on the wall plane (patch is 1 cm in front)
cnt = dict(seen=0, wall=0, behind=0, nodepth=0, occ=0, other=0); beh = []; kfs = set(); per = {}
for k in range(N):
    T = cam["T"][k]; c = T[:3, 3]; sd = float((c - P[0]) @ n)
    if sd < 0.25 or sd > 4.5: continue
    X = (P - c) @ T[:3, :3]; z = X[:, 2]; dist = np.linalg.norm(P - c, axis=1); cosv = sd / dist
    with np.errstate(all="ignore"): u, v = X[:, 0] / z * fx + cx, X[:, 1] / z * fy + cy
    ok = (z > 0.2) & (dist < 4.5) & (cosv > 0.3) & (u > 3) & (u < w - 4) & (v > 3) & (v < h - 4)
    if ok.sum() < 20: continue
    dd = vtc.read_depth(cam["depth"][k])[np.round(v[ok]).astype(int), np.round(u[ok]).astype(int)]; zz = z[ok]; tol = 0.04 + 0.012 * zz
    wl = (dd > 0) & (np.abs(dd - zz) <= tol); th = dd > zz + 0.15; nd = dd <= 0; oc = (dd > 0) & (dd < zz - tol)
    cnt["seen"] += int(ok.sum()); cnt["wall"] += int(wl.sum()); cnt["behind"] += int(th.sum()); cnt["nodepth"] += int(nd.sum()); cnt["occ"] += int(oc.sum()); cnt["other"] += int((~(wl | th | nd | oc)).sum())
    per[k] = (int(ok.sum()), int(wl.sum()), int(th.sum()), int(nd.sum()))
    if th.any(): kfs.add(k); beh.append(c + (P[ok][th] - c) * (dd[th] / zz[th])[:, None])
print("keyframes looking at the mirror glass:", len(per), "of", N)
print("looks", cnt, {k: round(100 * v / cnt["seen"], 1) for k, v in cnt.items()})
B = np.concatenate(beh); print("behind points", len(B), "from keyframes", len(kfs), sorted(kfs))
off = (B - s[0]) @ n; print("behind distance (m) median/p90/max", np.round(np.percentile(-off, [50, 90, 100]), 2))
fc = V[F].mean(1); foff = (fc - s[0]) @ n
front = o3d.t.geometry.RaycastingScene(); front.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F[foff > 0.05].astype(np.uint32)))
def refl_agree(shift):
    o = (B - (s[0] + shift * n)) @ n; R = B - 2 * o[:, None] * n; dm = front.compute_distance(o3d.core.Tensor(R.astype(np.float32))).numpy(); return round(100 * float((dm < 0.06).mean()), 1), round(100 * float((dm < 0.10).mean()), 1), round(100 * float(np.median(dm)), 1)
for sh in (0.0, 0.2, 0.5, -0.2): print("reflect across plane shifted by", sh, "m -> % within 6 cm / 10 cm / median cm to the scan in front:", refl_agree(sh))
# ───── what was removed
fx_, fz_ = (fc - s[0]) @ e1, (fc - s[0]) @ e2; ar = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
D = drop; inpr = (fx_ > 0) & (fx_ < W_) & (fz_ > 0) & (fz_ < H_)
print("removed faces", int(D.sum()), "area m2", round(float(ar[D].sum()), 2))
print("  removed IN FRONT of the patch plane (>0 cm):", int((D & (foff > 0.0)).sum()), " >2 cm:", int((D & (foff > 0.02)).sum()), " max front off cm", round(100 * float(foff[D].max()), 1))
print("  removed inside the patch outline prism:", int((D & inpr).sum()), "area", round(float(ar[D & inpr].sum()), 2), "| of these within 6 cm of the wall:", int((D & inpr & (foff > -0.07)).sum()), "area", round(float(ar[D & inpr & (foff > -0.07)].sum()), 2))
print("  removed outside the prism:", int((D & ~inpr).sum()), "area", round(float(ar[D & ~inpr].sum()), 2), "behind distance p50/p95/max", np.round(np.percentile(-foff[D & ~inpr], [50, 95, 100]), 2))
print("  removed faces lateral extent along wall (m, 0..W is the patch):", np.round(np.percentile(fx_[D], [0, 5, 50, 95, 100]), 2), "height z", np.round(np.percentile(fc[D][:, 2], [0, 5, 50, 95, 100]), 2))
# how much scan exists behind this wall plane at all, and how much of it survives
bh = foff < -0.06; near = bh & (np.abs(fx_ - W_ / 2) < 6)
print("  faces behind the wall plane (within 6 m along the wall):", int(near.sum()), "area", round(float(ar[near].sum()), 2), "-> removed", int((near & D).sum()), "kept", int((near & ~D).sum()), "kept area", round(float(ar[near & ~D].sum()), 2))
kb = near & ~D; print("  kept-behind faces: lateral", np.round(np.percentile(fx_[kb], [0, 25, 50, 75, 100]), 2), "behind", np.round(np.percentile(-foff[kb], [0, 50, 100]), 2), "z", np.round(np.percentile(fc[kb][:, 2], [0, 50, 100]), 2))
# Boundary prim: is the mirror wall an outer wall of the room?
if "Boundary" in G:
    bv = G["Boundary"][0]; bo = (bv - s[0]) @ n; bx = (bv - s[0]) @ e1; m = np.abs(bx - W_ / 2) < 1.5
    print("  Boundary vertices near the mirror: offset from the patch plane (m) min/median/max", np.round([bo[m].min(), np.median(bo[m]), bo[m].max()], 2) if m.any() else None)
np.savez("geom.npz", s=s, e1=e1, e2=e2, n=n, W=W_, H=H_)
json.dump({str(k): v for k, v in per.items()}, open("per_kf.json", "w"))
