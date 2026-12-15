"""Comparison only: hand-coded patrol route (from the metadata) vs the robot's own route. Run after c5."""
import json

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import explore as ex
import planlib as pl
import site_world as sw
import viz
from common import OUT, FIG

grid, free, meta = sw.build_site(2)
E = ex.Explorer(grid, free, sw.GATE_BASE)
reach = E.reachable_truth()
nav = pl.keep_component(pl.navigable(free, ~free, grid.res), grid.w2g(*sw.GATE_BASE))
G = pl.NavGraph(nav, grid.res)

wps = {w["id"]: w["position"][:2] for w in meta["waypoints"]}
rd = meta["route_display"]
seq = []
for tok in rd["order"]:
    if tok == "via":
        seq += [tuple(v[:2]) for v in rd["via"]]
    else:
        seq.append(tuple(wps[tok]))
cells = [pl.nearest_true(nav, grid.w2g(*p)) for p in seq]
dist, pred = G.dijkstra(cells)
path = []
for i in range(len(cells) - 1):
    p = pl.smooth_path(nav, G.path(pred[i], G.node(cells[i]), G.node(cells[i + 1])))
    path += p if not path else p[1:]
hand_xy = pl.cells_to_xy(grid, path)
hcov, hseen = pl.coverage_of_path(grid, reach, hand_xy)
hlen = pl.path_length(hand_xy)

z = np.load(OUT / "c5_construction_site_state.npz")
own_xy = z["patrol"]
ocov, oseen = pl.coverage_of_path(grid, reach, own_xy)
olen = pl.path_length(own_xy)
print(f"hand-coded: {hlen:.0f} m, {100 * hcov:.1f}% seen | own: {olen:.0f} m, {100 * ocov:.1f}% seen "
      f"(reachable area {reach.sum() * grid.res ** 2:.0f} m2)")
json.dump(dict(hand_len=hlen, hand_seen=hcov, own_len=olen, own_seen=ocov, n_waypoints=len(wps)),
          open(OUT / "metrics_handcoded.json", "w"), indent=1)

fig, axs = viz.new_fig("Hand-coded patrol route vs the robot's own route (construction site, same sensor model)", nax=2)
fig.subplots_adjust(left=0.04, right=0.99, top=0.88, bottom=0.07, wspace=0.12)
for ax, xy, sn, cv, ln, t, col in [(axs[0], hand_xy, hseen, hcov, hlen, "Hand-coded route (12 given waypoints)", "tab:purple"),
                                   (axs[1], own_xy, oseen, ocov, olen, "Robot's own route (no coordinates given)", "tab:blue")]:
    rgb = np.ones(grid.shape + (3,))
    rgb[~free] = (0.15, 0.15, 0.15)
    rgb[free & ~reach] = (0.85, 0.85, 0.85)
    rgb[reach & sn] = (0.72, 0.93, 0.72)
    rgb[reach & ~sn] = (1.0, 0.72, 0.68)
    viz.show(ax, rgb, grid)
    ax.plot(*xy.T, "-", color=col, lw=2.2)
    ax.plot(*sw.GATE_BASE, "*", color="gold", ms=22, mec="k", zorder=10)
    ax.set_title(f"{t}\n{ln:.0f} m, {ln / pl.SPEED / 60:.1f} min, {100 * cv:.1f}% of reachable area seen", fontsize=16)
fig.text(0.5, 0.012, "green = seen, red = not seen, light grey = unreachable. The hand-coded waypoints were read from the metadata only for this comparison.",
         ha="center", fontsize=13)
viz.save(fig, FIG / "handcoded_vs_own.png")
