"""Floating-debris cleanup for a fused TSDF mesh (map frame, Z up).  Experiment outside the repo.

clean(mesh_in, out_dir, step1=True, step2=True, step3=True, ...) -> stats dict
  step 1  delete a component if bbox diagonal < tiny_diag (0.10 m) AND < tiny_tris (200) triangles AND no other component within near_r (0.05 m)
  step 2  support VETO for small pieces (longest bbox side < small_side 0.3 m and < small_tris 2000 triangles): deleted only if unsupported.
          supported = lowest point within sup_h (0.08) of floor | any vertex within sup_h of ceiling | any vertex within sup_h of a wall plane
                      | a surviving component within sup_below (0.10) below it overlapping >= overlap_frac (0.30) of its footprint
                      | within near_r (0.05) of a surviving component.  Support is transitive (fixed point / BFS over survivors).
  step 3  bigger unsupported pieces (mid-size, never deleted) are written to review.ply ; total deletion capped at max_del_frac (2 %) of triangles
Writes clean.ply, removed.ply (debug), review.ply, stats.json, floor.npz (the floor / ceiling height fields).
"""
import os, sys, json, time
import numpy as np, open3d as o3d
from scipy.spatial import cKDTree
from scipy import ndimage


# ----------------------------------------------------------------------------- floor / ceiling / walls
class HeightField:
    """z(x,y) of the floor (kind='floor') or ceiling (kind='ceil') from cell-wise horizontal-surface peaks, robustly smoothed."""
    def __init__(self, V, N, kind="floor", cell=0.5, bin_=0.02, grid=0.25):
        self.kind = kind
        sgn = 1 if kind == "floor" else -1
        sel = (N[:, 2] * sgn > 0.9)                      # up-facing for the floor, down-facing for the ceiling
        P = V[sel]
        ij = np.floor(P[:, :2] / cell).astype(np.int64)
        key = ij[:, 0] * 1000003 + ij[:, 1]
        order = np.argsort(key, kind="stable"); key = key[order]; P = P[order]; ij = ij[order]
        cuts = np.flatnonzero(np.diff(key)) + 1
        cx, cz = [], []
        for a, b in zip(np.r_[0, cuts], np.r_[cuts, len(key)]):
            if b - a < 40: continue
            z = P[a:b, 2]
            nb = int(np.ceil((z.max() - z.min()) / bin_)) + 1
            h = np.bincount(np.floor((z - z.min()) / bin_).astype(int), minlength=nb)
            h = np.convolve(h, [1, 1, 1], "same")        # +-1 bin smoothing
            ok = np.flatnonzero((h >= 0.4 * h.max()) & (h >= 40))
            if not len(ok): continue
            b_ = ok[0] if kind == "floor" else ok[-1]    # lowest strong layer (floor) / highest strong layer (ceiling)
            m = np.abs(z - (z.min() + (b_ + .5) * bin_)) < 1.5 * bin_
            cx.append((ij[a, 0] + .5) * cell); cx.append((ij[a, 1] + .5) * cell); cz.append(float(np.median(z[m])))
        cxy = np.array(cx).reshape(-1, 2); cz = np.array(cz)
        self.n_cells_raw = len(cz)
        valid = np.ones(len(cz), bool)
        tr = cKDTree(cxy)
        for _ in range(4):                               # reject cells that disagree with the local median (desk tops, mirror ghosts)
            vt = cKDTree(cxy[valid]); vz = cz[valid]; ok = np.zeros(len(cz), bool)
            for i, nb in enumerate(vt.query_ball_point(cxy, 2.5)):
                if len(nb) < 3: ok[i] = False; continue
                med = np.median(vz[nb])
                ok[i] = (cz[i] - med) * sgn < 0.08 and (cz[i] - med) * sgn > -0.15 if kind == "floor" else abs(cz[i] - med) < 0.10
            if (ok == valid).all(): break
            valid = ok
        self.xy, self.z = cxy[valid], cz[valid]; self.n_cells = int(valid.sum())
        # regular grid with Gaussian-weighted average of valid cell estimates (sigma 0.75 m), nearest fallback far away
        self.g = grid; self.lo = P[:, :2].min(0) - 0.5; hi = P[:, :2].max(0) + 0.5
        nx, ny = np.ceil((hi - self.lo) / grid).astype(int) + 1
        gx, gy = np.meshgrid(self.lo[0] + np.arange(nx) * grid, self.lo[1] + np.arange(ny) * grid, indexing="ij")
        q = np.c_[gx.ravel(), gy.ravel()]; vt = cKDTree(self.xy)
        K = min(24, len(self.xy)); dd, ii = vt.query(q, k=K, distance_upper_bound=2.25, workers=2)
        fin = np.isfinite(dd); w = np.where(fin, np.exp(-0.5 * (np.where(fin, dd, 0) / 0.75) ** 2), 0.0)
        zz = self.z[np.minimum(ii, len(self.z) - 1)]
        d1, i1 = vt.query(q)
        out = np.where(w.sum(1) > 1e-6, (w * zz).sum(1) / np.maximum(w.sum(1), 1e-12), self.z[i1])
        self.grid_z = out.reshape(nx, ny); self.far = (d1 > 3.0).reshape(nx, ny)

    def __call__(self, xy):
        f = (np.asarray(xy) - self.lo) / self.g
        f = np.clip(f, 0, np.array(self.grid_z.shape) - 1.001)
        return ndimage.map_coordinates(self.grid_z, [f[:, 0], f[:, 1]], order=1, mode="nearest")

    def save(self, path):
        np.savez(path, grid_z=self.grid_z, lo=self.lo, g=self.g, cells_xy=self.xy, cells_z=self.z)


class CeilingLayers:
    """All strong down-facing horizontal layers at >= min_h above the floor, per 0.5 m cell (handles two ceiling levels and slow drift)."""
    def __init__(self, V, N, floor, min_h=1.8, cell=0.5, bin_=0.02, min_verts=60, h=0.08):
        sel = np.flatnonzero(N[:, 2] < -0.9); sel = sel[V[sel, 2] - floor(V[sel, :2]) >= min_h]; P = V[sel]
        ij = np.floor(P[:, :2] / cell).astype(np.int64); key = ij[:, 0] * 1000003 + ij[:, 1]
        order = np.argsort(key, kind="stable"); key = key[order]; P = P[order]; ij = ij[order]
        cuts = np.flatnonzero(np.diff(key)) + 1; pts = []
        for a, b in zip(np.r_[0, cuts], np.r_[cuts, len(key)]):
            z = P[a:b, 2]
            if len(z) < min_verts: continue
            lo = z.min(); hc = np.bincount(np.floor((z - lo) / bin_).astype(int)); hs = np.convolve(hc, [1, 1, 1], "same")
            for i in np.flatnonzero((hs >= min_verts) & (hs >= np.r_[0, hs[:-1]]) & (hs >= np.r_[hs[1:], 0])):
                pts.append(((ij[a, 0] + .5) * cell, (ij[a, 1] + .5) * cell, lo + (i + .5) * bin_))
        self.pts = np.array(pts).reshape(-1, 3); self.cell = cell; self.n_layers = len(self.pts)
        self.sx = (cell / 2) / h                    # scale z so that the max-norm ball is a (cell/2 x cell/2 x 0.08) box
        self.tree = cKDTree(self.pts * [1, 1, self.sx]) if len(self.pts) else None
        self.n_cells = len(np.unique(self.pts[:, :2], axis=0)) if len(self.pts) else 0; self.n_cells_raw = self.n_cells
        self.z = self.pts[:, 2] if len(self.pts) else np.zeros(0); self.xy = self.pts[:, :2]
    def near(self, X, h=0.08):
        if self.tree is None: return np.zeros(len(X), bool)
        d, _ = self.tree.query(X * [1, 1, self.sx], k=1, p=np.inf, distance_upper_bound=self.cell / 2 + 1e-6)
        return np.isfinite(d)
    def save(self, path): np.savez(path, pts=self.pts)


def _ckey(s, z):
    return np.floor(s / 0.1).astype(np.int64) * 100003 + (np.floor(z / 0.1).astype(np.int64) + 5000)


class Walls:
    """Vertical planes by seeded RANSAC on vertices with horizontal normals. Finite extent via a 10 cm occupancy grid in (s, z)."""
    def __init__(self, V, N, n_max=14, tol=0.03, trials=300, min_cells=150, seed=0):
        rng = np.random.default_rng(seed)
        H = np.flatnonzero((np.abs(N[:, 2]) < 0.25) & (np.linalg.norm(N[:, :2], axis=1) > 0.5))
        pool = H.copy(); self.planes = []
        nh = N[:, :2] / np.maximum(np.linalg.norm(N[:, :2], axis=1, keepdims=True), 1e-9)
        for _ in range(n_max):
            if len(pool) < 3000: break
            sub = pool[rng.permutation(len(pool))[:60000]]
            best, bi = 0, None
            for t in rng.permutation(len(sub))[:trials]:
                p = V[sub[t], :2]; n = nh[sub[t]]
                inl = (np.abs((V[sub, :2] - p) @ n) < tol) & (np.abs(nh[sub] @ n) > 0.9)
                if inl.sum() > best: best, bi = inl.sum(), (p.copy(), n.copy())
            if bi is None: break
            p, n = bi
            for _ in range(2):                           # refine on the full pool: PCA of inlier xy
                inl = (np.abs((V[pool, :2] - p) @ n) < tol) & (np.abs(nh[pool] @ n) > 0.9)
                if inl.sum() < 50: break
                Q = V[pool[inl], :2]; p = Q.mean(0); u, s, vt = np.linalg.svd(Q - p, full_matrices=False); n = vt[1]
                if n @ bi[1] < 0: n = -n
            inl = (np.abs((V[pool, :2] - p) @ n) < tol) & (np.abs(nh[pool] @ n) > 0.9)
            idx = pool[inl]
            ax = np.array([-n[1], n[0]]); s_ = (V[idx, :2] - p) @ ax; z_ = V[idx, 2]
            cells = np.unique(_ckey(s_, z_))
            if len(cells) < min_cells: break
            self.planes.append(dict(p=p, n=n, ax=ax, cells=cells, n_verts=int(len(idx)), area_m2=len(cells) * 0.01))
            pool = pool[~inl]
        for pl in self.planes:                           # dilate occupancy by one cell
            c = pl["cells"]; s = np.floor_divide(c, 100003); zz = c - s * 100003
            ks = set()
            for ds in (-1, 0, 1):
                for dz in (-1, 0, 1): ks.update(((s + ds) * 100003 + (zz + dz)).tolist())
            pl["occ"] = np.array(sorted(ks), np.int64)

    def near(self, X, h=0.08):
        """bool per row of X (n,3): within h of a wall plane (and over an occupied part of it)"""
        out = np.zeros(len(X), bool)
        for pl in self.planes:
            d = (X[:, :2] - pl["p"]) @ pl["n"]; m = np.abs(d) < h
            if not m.any(): continue
            s = (X[m, :2] - pl["p"]) @ pl["ax"]
            k = _ckey(s, X[m, 2])
            out[np.flatnonzero(m)[np.isin(k, pl["occ"])]] = True
        return out


# ----------------------------------------------------------------------------- main routine
def _comp_stats(V, F, tl, ncomp):
    vl = np.full(len(V), -1, np.int64); vl[F.ravel()] = np.repeat(tl, 3)
    lo = np.full((ncomp, 3), np.inf); hi = np.full((ncomp, 3), -np.inf)
    used = np.flatnonzero(vl >= 0)
    for a in range(3):
        np.minimum.at(lo[:, a], vl[used], V[used, a]); np.maximum.at(hi[:, a], vl[used], V[used, a])
    return vl, lo, hi


def sub_mesh(m, tri_mask):
    """copy of m containing only triangles where tri_mask"""
    mm = o3d.geometry.TriangleMesh(m)
    mm.remove_triangles_by_mask(~tri_mask); mm.remove_unreferenced_vertices(); return mm


def clean(mesh_in, out_dir, step1=True, step2=True, step3=True, tiny_diag=0.10, tiny_tris=200, near_r=0.05,
          small_side=0.30, small_tris=2000, sup_h=0.08, sup_below=0.10, overlap_frac=0.30, giant_tris=20000,
          max_del_frac=0.02, tiny_neighbors_count=True, fields=None, log=print):
    """tiny_neighbors_count=False: in step 1 only components with >= tiny_tris triangles count as 'other component nearby' (ablation)."""
    t0 = time.time(); os.makedirs(out_dir, exist_ok=True)
    m = o3d.io.read_triangle_mesh(mesh_in); m.compute_vertex_normals()
    V = np.asarray(m.vertices); F = np.asarray(m.triangles); N = np.asarray(m.vertex_normals)
    tl, cnt, area = m.cluster_connected_triangles(); tl = np.asarray(tl); cnt = np.asarray(cnt); area = np.asarray(area); nc = len(cnt)
    vl, lo, hi = _comp_stats(V, F, tl, nc); ext = hi - lo; diag = np.linalg.norm(ext, axis=1); side = ext.max(1)
    log(f"[{time.time()-t0:.0f}s] {len(V)} verts {len(F)} tris {nc} components")
    if fields is None:
        floor = HeightField(V, N, "floor"); ceil = CeilingLayers(V, N, floor); walls = Walls(V, N)
    else:
        floor, ceil, walls = (fields["floor"], fields["ceil"], fields["walls"]) if isinstance(fields, dict) else fields
    log(f"[{time.time()-t0:.0f}s] floor cells {floor.n_cells}/{floor.n_cells_raw}, ceiling cells {ceil.n_cells}/{ceil.n_cells_raw}, wall planes {len(walls.planes)}")
    if out_dir:
        floor.save(os.path.join(out_dir, "floor.npz")); ceil.save(os.path.join(out_dir, "ceil.npz"))
    tree = cKDTree(V)
    state = np.zeros(nc, np.int8)                         # 0 keep, 1 deleted step 1, 2 deleted step 2, 3 review (kept)
    # ---- neighbours within near_r : for every vertex of every non-giant component
    cand_mask = (cnt < giant_tris)
    cv = np.flatnonzero(cand_mask[np.maximum(vl, 0)] & (vl >= 0))            # vertices belonging to non-giant components
    nbl = tree.query_ball_point(V[cv], near_r, workers=2)
    nb_of = [set() for _ in range(nc)]
    for v, nbs in zip(cv, nbl):
        l = vl[v]; s = set(np.unique(vl[nbs]).tolist()) if len(nbs) > 1 else set()
        s.discard(l); s.discard(-1)
        if s: nb_of[l] |= s
    log(f"[{time.time()-t0:.0f}s] neighbour sets done ({len(cv)} verts)")
    # ---- step 1
    if step1:
        for c in np.flatnonzero((diag < tiny_diag) & (cnt < tiny_tris)):
            others = nb_of[c] if tiny_neighbors_count else {q for q in nb_of[c] if cnt[q] >= tiny_tris}
            if not others: state[c] = 1
    # ---- step 2 / 3 : support analysis for every non-giant surviving component
    small = (side < small_side) & (cnt < small_tris) & (state == 0)
    test = np.flatnonzero(cand_mask & (state == 0))                          # all surviving non-giant components
    vert_of = {}
    order = np.argsort(vl, kind="stable"); sl = vl[order]; starts = np.searchsorted(sl, np.arange(nc + 1))
    direct = np.zeros(nc, bool); why = np.zeros(nc, np.int8)                 # why: 1 floor 2 ceiling 3 wall
    rest = {}                                                                # c -> list of (supporter label, fraction)
    xy_tree = cKDTree(V[:, :2][vl >= 0]); idx_map = np.flatnonzero(vl >= 0)
    rng = np.random.default_rng(0)
    for c in test:
        ids = order[starts[c]:starts[c + 1]]; X = V[ids]
        rel = X[:, 2] - floor(X[:, :2])
        if rel.min() < sup_h: direct[c] = True; why[c] = 1; continue
        if ceil.near(X, sup_h).any(): direct[c] = True; why[c] = 2; continue
        if walls.near(X, sup_h).any(): direct[c] = True; why[c] = 3; continue
        low = X[:, 2].min()
        cells = np.unique(np.floor(X[:, :2] / 0.03).astype(np.int64), axis=0)
        if len(cells) > 150: cells = cells[rng.permutation(len(cells))[:150]]
        fp = (cells + .5) * 0.03
        hits = xy_tree.query_ball_point(fp, 0.03)
        cnts = {}
        for hh in hits:
            if not len(hh): continue
            g = idx_map[hh]; z = V[g, 2]; ok = (z >= low - sup_below) & (z <= low + 0.02)
            for l in np.unique(vl[g[ok]]):
                if l != c: cnts[l] = cnts.get(l, 0) + 1
        sup = [(int(l), n / len(fp)) for l, n in cnts.items() if n / len(fp) >= overlap_frac]
        if sup: rest[int(c)] = sup
    log(f"[{time.time()-t0:.0f}s] support tests done: direct {int(direct.sum())} of {len(test)}")

    def propagate(base_kept, nodes):
        """BFS: node becomes supported if direct, or neighbour/rest-supporter is kept."""
        kept = np.zeros(nc, bool); kept[base_kept] = True
        nodes_set = set(int(x) for x in nodes)
        feeds = {}                                                           # supporter -> nodes it supports
        for c in nodes_set:
            for q in nb_of[c]: feeds.setdefault(q, []).append(c)
            for q, _ in rest.get(c, []): feeds.setdefault(q, []).append(c)
        queue = [c for c in nodes_set if direct[c]]
        for c in queue: kept[c] = True
        for q in np.flatnonzero(kept): queue.append(int(q)) if int(q) not in nodes_set else None
        seen = set(queue)
        while queue:
            q = queue.pop()
            for c in feeds.get(q, ()):
                if not kept[c]:
                    kept[c] = True; queue.append(c)
        return kept

    # deletion (step 2): base = everything that is not a small candidate (they all survive), plus step-1 deleted excluded
    del2 = np.zeros(nc, bool)
    if step2:
        alive = (state == 0)
        base = np.flatnonzero(alive & ~small)
        kept = propagate(base, np.flatnonzero(small))
        del2 = small & ~kept
    # step 3: review = mid-size pieces not grounded (grounded BFS from giant components, among non-deleted)
    review = np.zeros(nc, bool)
    mid = cand_mask & (state == 0) & ~del2 & ~small
    if step3:
        base_g = np.flatnonzero(~cand_mask)
        g = propagate(base_g, np.flatnonzero(cand_mask & (state == 0) & ~del2))
        review = mid & ~g
    # cap deletions at max_del_frac of triangles: smallest first
    d1 = (state == 1); dele = d1 | del2
    tot = int(cnt.sum()); capped = False
    if cnt[dele].sum() > max_del_frac * tot:
        ids = np.flatnonzero(dele); ids = ids[np.argsort(cnt[ids], kind="stable")]
        keep_del = ids[np.cumsum(cnt[ids]) <= max_del_frac * tot]
        dele = np.zeros(nc, bool); dele[keep_del] = True; capped = True
    log(f"[{time.time()-t0:.0f}s] deleting {int(dele.sum())} components, {int(cnt[dele].sum())} tris ({100*cnt[dele].sum()/tot:.2f} %), capped={capped}; review {int(review.sum())}")
    tri_del = dele[tl]; tri_rev = review[tl] & ~tri_del
    kept_m = sub_mesh(m, ~tri_del); rem_m = sub_mesh(m, tri_del); rev_m = sub_mesh(m, tri_rev)
    for nme, mm in (("clean", kept_m), ("removed", rem_m), ("review", rev_m)):
        if len(mm.triangles): o3d.io.write_triangle_mesh(os.path.join(out_dir, nme + ".ply"), mm)
    stats = dict(mesh_in=mesh_in, triangles=tot, vertices=int(len(V)), components=nc,
                 deleted_components=int(dele.sum()), deleted_triangles=int(cnt[dele].sum()), deleted_tri_pct=round(100 * float(cnt[dele].sum()) / tot, 3),
                 deleted_area_pct=round(100 * float(area[dele].sum() / area.sum()), 3), capped=capped,
                 step1_deleted=int((d1 & dele).sum()), step2_deleted=int((del2 & dele).sum()),
                 review_components=int(review.sum()), review_triangles=int(cnt[review].sum()),
                 small_candidates=int(small.sum()), direct_support=int(direct[test].sum()),
                 support_reason=dict(floor=int((why == 1).sum()), ceiling=int((why == 2).sum()), wall=int((why == 3).sum())),
                 wall_planes=len(walls.planes),
                 deleted_max_side_m=round(float(side[dele].max()), 4) if dele.any() else 0, deleted_max_diag_m=round(float(diag[dele].max()), 4) if dele.any() else 0,
                 deleted_max_tris=int(cnt[dele].max()) if dele.any() else 0, seconds=round(time.time() - t0, 1))
    # per-component info of everything deleted/review for the later pictures
    np.savez_compressed(os.path.join(out_dir, "comp_info.npz"), cnt=cnt, area=area, lo=lo, hi=hi, deleted=dele, review=review, direct=direct, small=small, why=why)
    json.dump(stats, open(os.path.join(out_dir, "stats.json"), "w"), indent=1)
    return stats, dict(floor=floor, ceil=ceil, walls=walls)
