"""Rasterize the procedural construction-site metadata into a 2-D occupancy world.

Only object geometry is used (bboxes + traversability labels). The hand-coded
`waypoints` / `route_display` are deliberately NOT read here.
"""
import json
import numpy as np
from planlib import Grid

import os
META = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sim", "site_metadata_stage{}.json")
RES = 0.1
EXTENT = (40.0, 30.0)
GATE_BASE = (1.6, 15.0)
# doorways in the in-progress block walls (axis of the wall line, its coordinate, wall span, doorway span);
# from generate_site.py DOORS: ramp side on x=20.5 (y 12.8-15.6) and south steps on y=4.5 (x 28.4-30.6)
DOORWAYS = [("y", 20.5, 10.5, 16.5, 12.8, 15.6), ("x", 4.5, 26.5, 32.5, 28.4, 30.6)]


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
        if o["class"] == "wall":                 # in-progress block walls keep their doorways (generate_site.py DOORS)
            (wx0, wy0, _), (wx1, wy1, _) = o["bbox"]
            for (axis, c, a0, a1, d0, d1) in DOORWAYS:
                on_line = (abs((wx0 + wx1) / 2 - c) < 0.15 and wy0 <= a1 and wy1 >= a0) if axis == "y" else \
                          (abs((wy0 + wy1) / 2 - c) < 0.15 and wx0 <= a1 and wx1 >= a0)
                if on_line:                       # door spans d0..d1 along the wall, from slab level to +2.2 m
                    if axis == "y":
                        rr0, rr1, cc0, cc1 = _cells(grid, ((wx0, d0, 0), (wx1, d1, 0)))
                    else:
                        rr0, rr1, cc0, cc1 = _cells(grid, ((d0, wy0, 0), (d1, wy1, 0)))
                    hit[max(rr0 - r0, 0):max(rr1 - r0, 0), max(cc0 - c0, 0):max(cc1 - c0, 0)] = False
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
