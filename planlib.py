"""Grid planning toolbox shared by every stage.

Conventions: a grid is a 2-D array indexed [row, col]; col <-> x, row <-> y.
`Grid.origin` is the world (x, y) of the lower-left corner of cell [0, 0];
`Grid.res` is the cell size in metres.  Boolean masks are used throughout:
    free  - cell known to be traversable floor
    occ   - cell known to be an obstacle
    nav   - free cells at least `robot_radius` away from any obstacle
"""
import heapq
import math
from dataclasses import dataclass

import numpy as np
from numba import njit
from scipy import ndimage as ndi
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

ROBOT_RADIUS = 0.30      # m, obstacle inflation
SENSE_RANGE = 6.0        # m, inspection "see" range
SPEED = 0.6              # m/s used for time estimates


@dataclass
class Grid:
    res: float
    origin: tuple          # (x0, y0) world coordinates of the lower-left corner
    shape: tuple           # (rows, cols)

    def w2g(self, x, y):
        return (int(math.floor((y - self.origin[1]) / self.res)),
                int(math.floor((x - self.origin[0]) / self.res)))

    def g2w(self, r, c):
        return (self.origin[0] + (c + 0.5) * self.res,
                self.origin[1] + (r + 0.5) * self.res)

    def extent(self):
        x0, y0 = self.origin
        return (x0, x0 + self.shape[1] * self.res, y0, y0 + self.shape[0] * self.res)


# ----------------------------------------------------------------------------
# basic masks
# ----------------------------------------------------------------------------
def navigable(free, occ, res, radius=ROBOT_RADIUS):
    """free cells farther than `radius` from every obstacle."""
    d = ndi.distance_transform_edt(~occ) * res
    return free & (d > radius)


def keep_component(mask, seed_rc):
    """connected component (8-neighbour) of `mask` containing seed (nearest cell if seed is off-mask)."""
    lab, _ = ndi.label(mask)          # 4-connected == connectivity of NavGraph (no corner cutting)
    r, c = seed_rc
    if lab[r, c] == 0:
        idx = np.argwhere(mask)
        if len(idx) == 0:
            return mask
        r, c = idx[np.argmin(((idx - [r, c]) ** 2).sum(1))]
    return lab == lab[r, c]


def nearest_true(mask, rc):
    if mask[rc]:
        return tuple(rc)
    idx = np.argwhere(mask)
    j = np.argmin(((idx - np.asarray(rc)) ** 2).sum(1))
    return tuple(idx[j])


# ----------------------------------------------------------------------------
# visibility (ray casting)
# ----------------------------------------------------------------------------
@njit(cache=True)
def _cast(block, r0, c0, max_cells, nrays, out):
    H, W = block.shape
    for k in range(nrays):
        a = 2.0 * math.pi * k / nrays
        dr = math.sin(a) * 0.5
        dc = math.cos(a) * 0.5
        r = r0 + 0.0
        c = c0 + 0.0
        for _ in range(int(2 * max_cells) + 1):
            ri = int(math.floor(r + 0.5))
            ci = int(math.floor(c + 0.5))
            if ri < 0 or ci < 0 or ri >= H or ci >= W:
                break
            if block[ri, ci]:
                break
            out[ri, ci] = True
            r += dr
            c += dc


def visible_from(block, rc, range_m, res, out=None):
    """mask of cells seen from cell `rc`; `block` = cells that stop a ray (obstacles + unknown)."""
    if out is None:
        out = np.zeros(block.shape, dtype=np.bool_)
    mc = range_m / res
    nrays = int(max(360, math.ceil(2 * math.pi * mc * 1.5)))
    _cast(block, rc[0], rc[1], mc, nrays, out)
    return out


def seen_by_path(free, block, cells_rc, range_m, res):
    """union of cells seen from a list of (r, c) poses."""
    out = np.zeros(free.shape, dtype=np.bool_)
    for rc in cells_rc:
        visible_from(block, rc, range_m, res, out)
    return out & free


# ----------------------------------------------------------------------------
# graph search on the navigable grid
# ----------------------------------------------------------------------------
class NavGraph:
    """8-connected graph over `nav` cells, for geodesic distances and paths."""

    def __init__(self, nav, res):
        self.nav, self.res = nav, res
        H, W = nav.shape
        self.idx = -np.ones(nav.shape, dtype=np.int64)
        cells = np.argwhere(nav)
        self.cells = cells
        self.idx[nav] = np.arange(len(cells))
        rows, cols, wts = [], [], []
        for dr, dc in [(0, 1), (1, 0), (1, 1), (1, -1)]:
            r2 = cells[:, 0] + dr
            c2 = cells[:, 1] + dc
            ok = (r2 >= 0) & (r2 < H) & (c2 >= 0) & (c2 < W)
            a = np.flatnonzero(ok)
            b = self.idx[r2[a], c2[a]]
            m = b >= 0
            if dr and dc:   # diagonal: both side cells must be navigable too (no corner cutting)
                m &= nav[cells[a, 0], c2[a]] & nav[r2[a], cells[a, 1]]
            rows.append(a[m]); cols.append(b[m])
            wts.append(np.full(m.sum(), res * math.hypot(dr, dc)))
        rows = np.concatenate(rows); cols = np.concatenate(cols); wts = np.concatenate(wts)
        n = len(cells)
        self.A = csr_matrix((wts, (rows, cols)), shape=(n, n))
        self.A = self.A + self.A.T

    def node(self, rc):
        return int(self.idx[rc])

    def dijkstra(self, rcs, limit=np.inf):
        nodes = [self.node(rc) for rc in rcs]
        return dijkstra(self.A, directed=False, indices=nodes, return_predecessors=True, limit=limit)

    def path(self, preds_row, src_node, dst_node):
        out = [dst_node]
        while out[-1] != src_node:
            p = preds_row[out[-1]]
            if p < 0:
                return None
            out.append(p)
        out.reverse()
        return [tuple(self.cells[n]) for n in out]


def los_free(nav, a, b):
    """straight line between cells a,b stays inside nav (sampled at 0.5 cell)."""
    n = int(max(abs(a[0] - b[0]), abs(a[1] - b[1])) * 2) + 1
    rr = np.rint(np.linspace(a[0], b[0], n)).astype(int)
    cc = np.rint(np.linspace(a[1], b[1], n)).astype(int)
    return bool(nav[rr, cc].all())


def smooth_path(nav, cells):
    """light smoothing: greedy line-of-sight shortcutting (never leaves nav)."""
    if len(cells) < 3:
        return list(cells)
    out = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not los_free(nav, cells[i], cells[j]):
            j -= 1
        out.append(cells[j])
        i = j
    return out


def resample(path_xy, step=0.1):
    p = np.asarray(path_xy, float)
    if len(p) < 2:
        return p
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    s = np.arange(0, d[-1], step)
    s = np.r_[s, d[-1]]
    return np.c_[np.interp(s, d, p[:, 0]), np.interp(s, d, p[:, 1])]


def path_length(path_xy):
    p = np.asarray(path_xy)
    return float(np.hypot(*np.diff(p, axis=0).T).sum()) if len(p) > 1 else 0.0


# ----------------------------------------------------------------------------
# view planning: candidates -> greedy set cover -> TSP
# ----------------------------------------------------------------------------
def candidate_viewpoints(nav_comp, spacing_cells):
    rr, cc = np.nonzero(nav_comp)
    keep = (rr % spacing_cells == 0) & (cc % spacing_cells == 0)
    return np.c_[rr[keep], cc[keep]]


def greedy_cover(free, block, cands, res, range_m=SENSE_RANGE, target=0.95, sub=2):
    """pick viewpoints until `target` of the free cells are seen. returns (indices, seen_mask).

    Rays are cast on the full grid; the cover bookkeeping uses every `sub`-th cell (memory)."""
    free = free[::sub, ::sub]
    free_idx = -np.ones(free.shape, dtype=np.int64)
    fcells = np.flatnonzero(free)
    free_idx.flat[fcells] = np.arange(len(fcells))
    rows, cols = [], []
    tmp = np.zeros(block.shape, dtype=np.bool_)
    for i, rc in enumerate(cands):
        tmp[:] = False
        visible_from(block, rc, range_m, res, tmp)
        ids = free_idx[tmp[::sub, ::sub] & free]
        rows.append(np.full(len(ids), i)); cols.append(ids)
    rows = np.concatenate(rows); cols = np.concatenate(cols)
    V = csr_matrix((np.ones(len(rows), dtype=np.float32), (rows, cols)), shape=(len(cands), len(fcells)))
    # cells that no navigable position can see (slivers behind thin obstacles) cannot be inspected: exclude them
    visible_any = np.asarray(V.getnnz(axis=0) > 0)
    unseen = visible_any.astype(np.float32)
    chosen = []
    total = float(unseen.sum())
    insp = np.zeros(free.shape, dtype=np.bool_)
    insp.flat[fcells[visible_any]] = True
    greedy_cover.inspectable_sub = insp
    while True:
        seen_frac = 1 - unseen.sum() / total
        if seen_frac >= target:
            break
        gain = V @ unseen
        j = int(np.argmax(gain))
        if gain[j] <= 0:
            break
        chosen.append(j)
        newly = V[j].indices
        unseen[newly] = 0
    seen = np.zeros(free.shape, dtype=np.bool_)
    seen.flat[fcells[visible_any & (unseen == 0)]] = True
    return chosen, seen


def tour_length(order, D):
    return sum(D[order[i], order[i + 1]] for i in range(len(order) - 1))


def nearest_neighbour(D, start=0):
    n = len(D)
    todo = set(range(n)); todo.remove(start)
    order = [start]
    while todo:
        last = order[-1]
        nxt = min(todo, key=lambda j: D[last, j])
        order.append(nxt); todo.remove(nxt)
    return order


def two_opt(order, D, max_pass=50):
    """closed tour 2-opt (order[0] fixed as base; tour returns to order[0])."""
    best = order + [order[0]]
    n = len(best)
    improved, passes = True, 0
    while improved and passes < max_pass:
        improved = False
        passes += 1
        for i in range(1, n - 2):
            for j in range(i + 1, n - 1):
                a, b, c, d = best[i - 1], best[i], best[j], best[j + 1]
                if D[a, c] + D[b, d] < D[a, b] + D[c, d] - 1e-9:
                    best[i:j + 1] = best[i:j + 1][::-1]
                    improved = True
    return best[:-1]


def solve_tsp(D):
    order = nearest_neighbour(D, 0)
    return two_opt(order, D)


def plan_view_patrol(free, occ, res, base_rc, range_m=SENSE_RANGE, target=0.95,
                     spacing_m=0.5, radius=ROBOT_RADIUS, end_rc=None):
    """Inspection patrol: viewpoints by greedy set cover, ordered by TSP, joined by A*-style paths.

    Returns dict(path_xy_cells, viewpoints (visit order), nav, seen, ...). All rc are cell indices.
    """
    nav = navigable(free, occ, res, radius)
    base_rc = nearest_true(nav, base_rc)
    nav = keep_component(nav, base_rc)
    block = ~free                       # obstacles + unknown stop rays
    sp = max(1, int(round(spacing_m / res)))
    cands = candidate_viewpoints(nav, sp)
    chosen, seen = greedy_cover(free, block, cands, res, range_m, target)
    if seen.sum() / max(greedy_cover.inspectable_sub.sum(), 1) < target and sp > 2:   # finer lattice fallback
        cands = candidate_viewpoints(nav, 2)
        chosen, seen = greedy_cover(free, block, cands, res, range_m, target)
    insp = np.kron(greedy_cover.inspectable_sub, np.ones((2, 2), bool))[:free.shape[0], :free.shape[1]]
    insp = np.pad(insp, ((0, free.shape[0] - insp.shape[0]), (0, free.shape[1] - insp.shape[1]))) & free
    vps = [tuple(cands[i]) for i in chosen]
    pts = [base_rc] + vps
    if end_rc is not None:                       # open tour: base -> viewpoints -> end (e.g. the stairs)
        end_rc = nearest_true(nav, end_rc)
        pts.append(end_rc)
    G = NavGraph(nav, res)
    dist, pred = G.dijkstra(pts)
    nodes = [G.node(p) for p in pts]
    D = dist[:, nodes].copy()
    if end_rc is not None:
        e = len(pts) - 1
        D[e, 0] = D[0, e] = -1e4                 # forced edge: the closed tour must pass end -> base, i.e. open tour base..end
    order = solve_tsp(D)
    if end_rc is not None:
        e = len(pts) - 1
        i = order.index(e)
        if order[(i + 1) % len(order)] != 0:     # make sure base directly follows end
            order = [order[0]] + order[1:][::-1]
            i = order.index(e)
        order = order[i + 1:] + order[:i + 1]    # rotate: ... starts after `end`, i.e. at base; ends at end
        assert order[0] == 0 and order[-1] == e, (order[0], order[-1])
    full = []
    seq = order if end_rc is not None else order + [order[0]]
    for a, b in zip(seq[:-1], seq[1:]):
        p = G.path(pred[a], nodes[a], nodes[b])
        p = smooth_path(nav, p)
        full.extend(p if not full else p[1:])
    visit = [pts[i] for i in order]
    return dict(nav=nav, base_rc=base_rc, viewpoints=visit[1:-1] if end_rc is not None else visit[1:],
                end_rc=end_rc, path_cells=full, inspectable=insp,
                seen_viewpoints=seen, n_candidates=len(cands))


# ----------------------------------------------------------------------------
# lawnmower (boustrophedon) comparison path
# ----------------------------------------------------------------------------
def plan_lawnmower(free, occ, res, base_rc, spacing_m=1.5, radius=ROBOT_RADIUS):
    nav = navigable(free, occ, res, radius)
    base_rc = nearest_true(nav, base_rc)
    nav = keep_component(nav, base_rc)
    step = max(1, int(round(spacing_m / res)))
    segs = []                           # (row, c_start, c_end)
    for r in range(step // 2, nav.shape[0], step):
        row = nav[r]
        lab, n = ndi.label(row)
        for k in range(1, n + 1):
            cs = np.flatnonzero(lab == k)
            if len(cs) >= 3:
                segs.append((r, cs[0], cs[-1]))
    # sweep order: by row, alternating direction (serpentine). Segments in the same row go left->right.
    ordered = []
    rows_sorted = sorted(set(s[0] for s in segs))
    for ri, r in enumerate(rows_sorted):
        rs = sorted([s for s in segs if s[0] == r], key=lambda s: s[1])
        if ri % 2:
            rs = rs[::-1]
            ordered += [(s[0], s[2], s[1]) for s in rs]
        else:
            ordered += [(s[0], s[1], s[2]) for s in rs]
    G = NavGraph(nav, res)
    wp = [base_rc]
    for r, a, b in ordered:
        wp += [(r, a), (r, b)]
    wp.append(base_rc)
    dist, pred = G.dijkstra(wp)
    nodes = [G.node(p) for p in wp]
    full = []
    for i in range(len(wp) - 1):
        p = G.path(pred[i], nodes[i], nodes[i + 1])
        if p is None:
            continue
        p = smooth_path(nav, p)
        full.extend(p if not full else p[1:])
    return dict(nav=nav, path_cells=full, base_rc=base_rc)


def cells_to_xy(grid, cells, step=0.1):
    xy = [grid.g2w(r, c) for r, c in cells]
    return resample(xy, step)


def poses_along(grid, path_xy, every=0.5):
    p = resample(path_xy, every)
    out = []
    for x, y in p:
        r, c = grid.w2g(x, y)
        if 0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]:
            out.append((r, c))
    return out


def coverage_of_path(grid, free, path_xy, range_m=SENSE_RANGE, every=0.5):
    block = ~free
    seen = seen_by_path(free, block, poses_along(grid, path_xy, every), range_m, grid.res)
    return float(seen.sum() / free.sum()), seen
