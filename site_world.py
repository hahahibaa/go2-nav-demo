"""Rasterize the procedural construction-site metadata into a 2-D occupancy world.

Only object geometry is used (bboxes + traversability labels). The hand-coded
`waypoints` / `route_display` are deliberately NOT read here.
"""
import json
import numpy as np
from planlib import Grid

META = "/mnt/c/Users/HIBA KHAN/go2_construction_sim/site_metadata_stage{}.json"
RES = 0.1
EXTENT = (40.0, 30.0)
GATE_BASE = (1.6, 15.0)


def _cells(grid, bb, pad=0.0):
    (x0, y0, _), (x1, y1, _) = bb
    r0, c0 = grid.w2g(x0 - pad, y0 - pad)
    r1, c1 = grid.w2g(x1 + pad, y1 + pad)
    H, W = grid.shape
    return max(r0, 0), min(r1 + 1, H), max(c0, 0), min(c1 + 1, W)


def build_site(stage=2, res=RES):
    meta = json.load(open(META.format(stage)))
    W, H = int(EXTENT[0] / res), int(EXTENT[1] / res)
    grid = Grid(res, (0.0, 0.0), (H, W))
    objs = meta["objects"]

    # 1. local ground height: raised slabs (bottom at ground, top <= 0.6 m)
    ground = np.zeros(grid.shape, np.float32)
    raised = []
    for o in objs:
        if o["class"] == "slab":
            (x0, y0, z0), (x1, y1, z1) = o["bbox"]
            if z0 < 0.1 and z1 <= 0.6:
                r0, r1, c0, c1 = _cells(grid, o["bbox"])
                ground[r0:r1, c0:c1] = np.maximum(ground[r0:r1, c0:c1], z1)
                if z1 >= 0.25:
                    raised.append(o)

    occ = np.zeros(grid.shape, bool)
    # 2. obstacles: non-traversable objects overlapping 0.05-0.60 m above local ground
    for o in objs:
        if o.get("traversability") != "non_traversable" or o["class"] in ("gate",):
            continue
        r0, r1, c0, c1 = _cells(grid, o["bbox"])
        if r1 <= r0 or c1 <= c0:
            continue
        zlo, zhi = o["bbox"][0][2], o["bbox"][1][2]
        g = ground[r0:r1, c0:c1]
        hit = (zlo < g + 0.60) & (zhi > g + 0.05)
        if o["class"] == "trench":               # a hole, not a bump
            hit[:] = True
        occ[r0:r1, c0:c1] |= hit

    # 3. raised slab edges are walls, except where a ramp / steps reach them
    openings = [o for o in objs if o["class"] in ("ramp", "stairs") and o["bbox"][1][2] <= 0.6]
    t = 0.1
    for s in raised:
        (x0, y0, _), (x1, y1, _) = s["bbox"]
        ring = np.zeros(grid.shape, bool)
        for (ax0, ay0, ax1, ay1) in [(x0, y0, x1, y0 + t), (x0, y1 - t, x1, y1),
                                     (x0, y0, x0 + t, y1), (x1 - t, y0, x1, y1)]:
            r0, c0 = grid.w2g(ax0, ay0); r1, c1 = grid.w2g(ax1, ay1)
            ring[max(r0, 0):r1 + 1, max(c0, 0):c1 + 1] = True
        for op in openings:
            r0, r1, c0, c1 = _cells(grid, op["bbox"], pad=0.3)
            ring[r0:r1, c0:c1] = False
        occ |= ring

    # 4. the fence is the world boundary; the gate is the opening at x=0, y 13..17
    occ[0, :] = True; occ[-1, :] = True; occ[:, -1] = True
    gate = (meta["site"]["gate"]["y"][0], meta["site"]["gate"]["y"][1])
    g0, g1 = grid.w2g(0, gate[0])[0], grid.w2g(0, gate[1])[0]
    occ[:, 0] = True
    occ[g0 + 1:g1, 0] = False
    # objects (stairs/ramps) are traversable so they never block
    free = ~occ
    return grid, free, meta
