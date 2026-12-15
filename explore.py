"""2-D unknown-site exploration simulator (frontier based) + patrol on the learned map.

The robot knows NOTHING at the start. It only ever uses `K`, the map it builds
from its own simulated 360-degree LiDAR (range 10 m, 1-degree beams).
`truth_free` is used only to simulate the sensor and to score the result.
"""
import json
import math
import os
import time

import numpy as np
from numba import njit
from scipy import ndimage as ndi

import planlib as pl

UNK, FREE, OCC = -1, 0, 1
LIDAR_RANGE = 10.0
STEP_M = 0.25
GAIN_W = 0.15            # metres of path cost traded per m^2 of unknown near a frontier
GAIN_R = 5.0             # m, radius over which unknown area is counted
MIN_FRONTIER_CELLS = 4   # ignore frontier clusters smaller than 0.4 m


@njit(cache=True)
def _sense(truth_occ, K, r0, c0, max_cells, nbeams):
    H, W = truth_occ.shape
    for k in range(nbeams):
        a = 2.0 * math.pi * k / nbeams
        dr = math.sin(a) * 0.5
        dc = math.cos(a) * 0.5
        r = float(r0)
        c = float(c0)
        for _ in range(int(2 * max_cells) + 1):
            ri = int(math.floor(r + 0.5))
            ci = int(math.floor(c + 0.5))
            if ri < 0 or ci < 0 or ri >= H or ci >= W:
                break
            if truth_occ[ri, ci]:
                K[ri, ci] = 1
                break
            K[ri, ci] = 0
            r += dr
            c += dc


def fill_holes(K):
    """unknown cells almost surrounded by known ones are beam gaps, not real unknown space."""
    unk = (K == UNK)
    known8 = ndi.convolve((~unk).astype(np.int8), np.ones((3, 3), np.int8), mode="constant") - (~unk)
    occ8 = ndi.convolve((K == OCC).astype(np.int8), np.ones((3, 3), np.int8), mode="constant")
    fill = unk & (known8 >= 6)
    K[fill & (occ8 >= 3)] = OCC
    K[fill & (occ8 < 3)] = FREE


class Explorer:
    def __init__(self, grid, truth_free, base_xy, seed_name=""):
        self.grid = grid
        self.res = grid.res
        self.truth_occ = ~truth_free
        self.truth_free = truth_free
        self.K = np.full(grid.shape, UNK, np.int8)
        self.base_xy = tuple(base_xy)
        self.pos = np.array(base_xy, float)
        self.traj = [self.pos.copy()]
        self.snaps = []             # (step, K copy, pos, frontier xy, traj_len)
        self.dist = 0.0
        self.max_cells = LIDAR_RANGE / self.res

    # --- sensing -----------------------------------------------------------
    def sense(self):
        r, c = self.grid.w2g(*self.pos)
        _sense(self.truth_occ, self.K, r, c, self.max_cells, 360)
        fill_holes(self.K)

    # --- frontiers ----------------------------------------------------------
    def navmap(self):
        free, occ = self.K == FREE, self.K == OCC
        nav = pl.navigable(free, occ, self.res)
        rc = self.grid.w2g(*self.pos)
        return pl.keep_component(nav, rc), nav

    def frontiers(self, nav):
        unk = self.K == UNK
        near_unk = ndi.binary_dilation(unk, structure=np.ones((3, 3)), iterations=2)
        fmask = nav & near_unk
        lab, n = ndi.label(fmask, structure=np.ones((3, 3)))
        return lab, n

    def choose(self, nav, blacklist):
        lab, n = self.frontiers(nav)
        if n == 0:
            return None
        rc0 = pl.nearest_true(nav, self.grid.w2g(*self.pos))
        G = pl.NavGraph(nav, self.res)
        dist, pred = G.dijkstra([rc0])
        dist, pred = dist[0], pred[0]
        unk_density = ndi.uniform_filter((self.K == UNK).astype(np.float32),
                                         size=int(2 * GAIN_R / self.res), mode="constant")
        gain_area = unk_density * (math.pi * GAIN_R ** 2)       # m^2 of unknown within GAIN_R
        sizes = ndi.sum(np.ones_like(lab), lab, range(1, n + 1))
        best, best_score = None, np.inf
        cells = np.argwhere(lab > 0)
        labs = lab[lab > 0]
        node_ids = G.idx[cells[:, 0], cells[:, 1]]
        dd = dist[node_ids]
        for k in range(1, n + 1):
            if sizes[k - 1] < MIN_FRONTIER_CELLS:
                continue
            m = labs == k
            d = dd[m]
            if not np.isfinite(d).any():
                continue
            j = np.argmin(d)
            tgt = tuple(cells[m][j])
            if any(math.hypot(tgt[0] - b[0], tgt[1] - b[1]) * self.res < 1.0 for b in blacklist):
                continue
            cen = cells[m].mean(0).astype(int)
            gain = gain_area[cen[0], cen[1]]
            score = d[j] - GAIN_W * gain
            if score < best_score:
                best_score, best = score, (tgt, G, pred, d[j])
        if best is None:
            return None
        tgt, G, pred, cost = best
        path = G.path(pred, G.node(rc0), G.node(tgt))
        path = pl.smooth_path(nav, path)
        return tgt, path, np.argwhere(lab > 0)

    # --- main loop -----------------------------------------------------------
    def run(self, snap_every=3, max_steps=6000, verbose=True):
        t0 = time.time()
        self.sense()
        blacklist, step, replans, stuck = [], 0, 0, 0
        while step < max_steps:
            nav_c, nav = self.navmap()
            sel = self.choose(nav_c, blacklist)
            if sel is None:
                break
            tgt, path, fcells = sel
            replans += 1
            wp = pl.resample([self.grid.g2w(*p) for p in path], STEP_M)[1:]
            moved = 0
            for k, p in enumerate(wp):
                self.dist += float(np.hypot(*(p - self.pos)))
                self.pos = np.array(p)
                self.traj.append(self.pos.copy())
                self.sense()
                step += 1
                moved += 1
                if step % snap_every == 0:
                    self._snap(step, fcells)
                if k % 4 == 3:                # re-check every ~1 m: is the target still a frontier?
                    nav_c2, _ = self.navmap()
                    lab, n = self.frontiers(nav_c2)
                    if lab[tgt] == 0:
                        break
            if moved <= 1:
                stuck += 1
                blacklist.append(tgt)
            else:
                stuck = 0
            if tgt in [tuple(b) for b in blacklist[-1:]] and stuck > 3:
                break
            # a target reached but still a frontier -> blacklist to avoid ping-pong
            nav_c2, _ = self.navmap()
            lab, _n = self.frontiers(nav_c2)
            if lab[tgt] > 0 and math.hypot(*(self.pos - np.array(self.grid.g2w(*tgt)))) < 0.5:
                blacklist.append(tgt)
        self._snap(step, np.zeros((0, 2), int))
        self.explore_time_s = self.dist / pl.SPEED
        self.wall = time.time() - t0
        if verbose:
            print(f"  explored {self.dist:.0f} m in {step} steps, {replans} replans, {self.wall:.0f}s wall")
        return self

    def _snap(self, step, fcells):
        fxy = []
        if len(fcells):
            lab, n = ndi.label(self._fmask(fcells), structure=np.ones((3, 3)))
            for k in range(1, n + 1):
                cs = np.argwhere(lab == k)
                if len(cs) >= MIN_FRONTIER_CELLS:
                    fxy.append(self.grid.g2w(*cs.mean(0)))
        self.snaps.append((step, self.K.copy(), self.pos.copy(), np.array(fxy).reshape(-1, 2), len(self.traj)))

    def _fmask(self, fcells):
        m = np.zeros(self.grid.shape, bool)
        m[fcells[:, 0], fcells[:, 1]] = True
        return m

    # --- scoring ----------------------------------------------------------
    def reachable_truth(self):
        """true free cells the robot could ever reach (connected nav region from base, plus its margin)."""
        nav = pl.navigable(self.truth_free, self.truth_occ, self.res)
        nav = pl.keep_component(nav, self.grid.w2g(*self.base_xy))
        near = ndi.binary_dilation(nav, structure=np.ones((3, 3)), iterations=int(round((pl.ROBOT_RADIUS + 0.1) / self.res)))
        return self.truth_free & near

    def mapped_fraction(self):
        reach = self.reachable_truth()
        return float(((self.K == FREE) & reach).sum() / reach.sum())


def plan_patrol_on_learned_map(ex):
    free, occ = ex.K == FREE, ex.K == OCC
    base_rc = ex.grid.w2g(*ex.base_xy)
    plan = pl.plan_view_patrol(free, occ, ex.res, base_rc)
    return plan


def save_memory(ex, plan, folder, patrol_xy, viewpoints_xy, meta):
    os.makedirs(folder, exist_ok=True)
    np.savez_compressed(os.path.join(folder, "map.npz"), K=ex.K, res=ex.res, origin=np.array(ex.grid.origin))
    json.dump(dict(base_xy=list(ex.base_xy), **meta), open(os.path.join(folder, "base.json"), "w"), indent=1)
    np.save(os.path.join(folder, "patrol_path.npy"), patrol_xy)
    np.save(os.path.join(folder, "viewpoints.npy"), viewpoints_xy)


def load_memory(folder):
    z = np.load(os.path.join(folder, "map.npz"))
    meta = json.load(open(os.path.join(folder, "base.json")))
    return (z["K"], float(z["res"]), tuple(z["origin"]), meta,
            np.load(os.path.join(folder, "patrol_path.npy")), np.load(os.path.join(folder, "viewpoints.npy")))
