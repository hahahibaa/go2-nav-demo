"""S2: POI mode - visit named points of interest in the best order, return to base, within a battery budget.

Distances are geodesic on the robot's OWN learned map (the C5 memory of the construction site).
"""
import itertools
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

ENDURANCE_H, RESERVE = 2.0, 0.30
POIS = [("Cutting station", "cutting_station_01"), ("Debris pile", "debris_01"),
        ("Trench by steel plate", "steel_plate_01"), ("Generator", "generator_01"), ("Column C2", "column_15")]   # in-progress grid column C2 (the completed building has column_01..09)

K, res, origin, meta, _, _ = ex.load_memory(OUT / "site_memory" / "construction_site")
grid = pl.Grid(res, origin, K.shape)
free, occ = K == ex.FREE, K == ex.OCC
nav = pl.keep_component(pl.navigable(free, occ, res), grid.w2g(*sw.GATE_BASE))
G = pl.NavGraph(nav, res)
objs = {o["name"]: o for o in json.load(open(sw.META.format(2)))["objects"]}
assert objs["column_15"].get("grid_id") == "C2", "POI 'Column C2' must be the in-progress grid column C2"

# a POI is "visited" at the reachable cell closest to the object (the object itself is solid)
targets = []
for label, oname in POIS:
    (x0, y0, _), (x1, y1, _) = objs[oname]["bbox"]
    cells = np.argwhere(nav)
    xy = np.array([grid.g2w(r, c) for r, c in cells])
    d = np.hypot(np.maximum(np.maximum(x0 - xy[:, 0], xy[:, 0] - x1), 0), np.maximum(np.maximum(y0 - xy[:, 1], xy[:, 1] - y1), 0))
    # prefer cells within 1.5 m of the object; take the one nearest the bbox
    j = int(np.argmin(d))
    targets.append((label, tuple(cells[j]), ((x0 + x1) / 2, (y0 + y1) / 2), float(d[j])))
base_rc = pl.nearest_true(nav, grid.w2g(*sw.GATE_BASE))
pts = [base_rc] + [t[1] for t in targets]
dist, pred = G.dijkstra(pts)
nodes = [G.node(p) for p in pts]
D = dist[:, nodes]
names = ["Base"] + [t[0] for t in targets]
print("geodesic distances [m] on the learned map:")
print(np.round(D, 1))

full_budget_m = ENDURANCE_H * 3600 * pl.SPEED                  # distance a full battery allows
usable_m = full_budget_m * (1 - RESERVE)
print(f"full battery {full_budget_m:.0f} m (2 h @ 0.6 m/s); usable after 30% reserve: {usable_m:.0f} m")


def tour_len(order):
    seq = [0] + list(order) + [0]
    return sum(D[a, b] for a, b in zip(seq[:-1], seq[1:]))


perms = list(itertools.permutations(range(1, len(pts))))
best = min(perms, key=tour_len)
given = tuple(range(1, len(pts)))
L_best, L_given = tour_len(best), tour_len(given)
worst = max(perms, key=tour_len)
print(f"best order {[names[i] for i in best]}: {L_best:.1f} m; given order {L_given:.1f} m; worst {tour_len(worst):.1f} m")
print(f"battery used by the best tour: {100 * L_best / full_budget_m:.1f}% of a full charge (limit {100 * (1 - RESERVE):.0f}%)")


# orienteering: with a reduced budget, which POIs can still be done (max count, then shortest)
def best_subset(budget):
    bestc = None
    for k in range(len(pts) - 1, 0, -1):
        for sub in itertools.combinations(range(1, len(pts)), k):
            for p in itertools.permutations(sub):
                L = tour_len(p)
                if L <= budget and (bestc is None or (len(p), -L) > (len(bestc[0]), -bestc[1])):
                    bestc = (p, L)
        if bestc:
            return bestc
    return ((), 0.0)


reduced = 0.7 * L_best
sub, Lsub = best_subset(reduced)
print(f"reduced budget {reduced:.0f} m -> visit {[names[i] for i in sub]} ({Lsub:.0f} m)")


def route_xy(order):
    seq = [0] + list(order) + [0]
    out = []
    for a, b in zip(seq[:-1], seq[1:]):
        p = G.path(pred[a], nodes[a], nodes[b])
        p = pl.smooth_path(nav, p)
        out.append(pl.cells_to_xy(grid, p))
    return out


legs = route_xy(best)
legs_sub = route_xy(sub) if sub else []
seq = [0] + list(best) + [0]
rows, cum = [], 0.0
for a, b, xy in zip(seq[:-1], seq[1:], legs):
    ln = pl.path_length(xy)
    cum += ln
    rows.append((names[a], names[b], ln, cum, cum / pl.SPEED / 60, 100 * cum / full_budget_m))
L_route = cum                         # driven (smoothed) route length; L_best is the raw grid-geodesic estimate
for r in rows:
    print("  %-22s -> %-22s %6.1f m   cum %6.1f m  %5.1f min  battery %4.1f%%" % r)
json.dump(dict(best_order=[names[i] for i in best], best_len=L_best, given_len=L_given, worst_len=tour_len(worst),
               total_min=L_best / pl.SPEED / 60, battery_pct=100 * L_best / full_budget_m, usable_m=usable_m,
               reduced_budget_m=reduced, reduced_visit=[names[i] for i in sub], reduced_len=Lsub,
               legs=[dict(frm=r[0], to=r[1], m=r[2]) for r in rows]),
          open(OUT / "metrics_s2.json", "w"), indent=1)

# ---- figure ---------------------------------------------------------------------------------------
fig, ax = viz.new_fig("POI mode: best visiting order, return to base, on the robot's own map")
fig.subplots_adjust(left=0.05, right=0.62, top=0.92, bottom=0.08)
viz.show(ax, viz.world_rgb(grid, None, K), grid)
cols = plt.cm.tab10(np.arange(len(legs)))
for i, (xy, c) in enumerate(zip(legs, cols)):
    ax.plot(*xy.T, "-", color=c, lw=3, zorder=5)
    mid = xy[len(xy) // 2]
    ax.annotate("", xy=xy[min(len(xy) - 1, len(xy) // 2 + 3)], xytext=xy[len(xy) // 2], arrowprops=dict(arrowstyle="-|>", color=c, lw=2), zorder=6)
for k, i in enumerate(best, 1):
    x, y = grid.g2w(*targets[i - 1][1])
    ax.plot(x, y, "o", color="crimson", ms=22, mec="k", zorder=8)
    ax.text(x, y, str(k), ha="center", va="center", color="w", fontsize=14, fontweight="bold", zorder=9)
    # label offsets chosen by hand so neighbouring labels (Column C2 / Trench) do not collide
    dx, dy, ha = {"Column C2": (-1.0, -1.7, "right"), "Trench by steel plate": (-1.0, 1.4, "right"),
                  "Debris pile": (0.0, -2.0, "center"), "Cutting station": (-1.0, -1.7, "right"),
                  "Generator": (1.0, -1.7, "left")}[targets[i - 1][0]]
    ax.text(x + dx, y + dy, targets[i - 1][0], fontsize=13, fontweight="bold", color="darkred",
            ha=ha, bbox=dict(fc="white", alpha=0.85, ec="none", pad=1), zorder=9)
ax.plot(*sw.GATE_BASE, "*", color="gold", ms=28, mec="k", zorder=10)
ax.text(sw.GATE_BASE[0] + 0.8, sw.GATE_BASE[1] - 1.5, "base (gate)", fontsize=13, fontweight="bold")
lines = ["Visit order (return to base)", ""]
lines += [f"{k}. {names[i]}" for k, i in enumerate(best, 1)]
lines += ["", f"{'leg':<44s}{'m':>5s}{'min':>7s}{'batt%':>7s}"]
for r in rows:
    lines.append(f"{r[0][:21]:<21s}->{r[1][:21]:<21s}{r[2]:5.1f}{r[4]:7.1f}{r[5]:7.1f}")
lines += ["", f"tour {L_route:.0f} m = {L_route / pl.SPEED / 60:.1f} min  ({100 * L_route / full_budget_m:.1f}% of a charge)",
          f"given order would be {L_given:.0f} m  (+{100 * (L_given / L_best - 1):.0f}%, grid distances)",
          f"budget: 2 h, 30% reserve -> {usable_m:.0f} m usable", "",
          f"With only {reduced:.0f} m of budget:", "  visit " + ", ".join(names[i] for i in sub)]
fig.text(0.635, 0.5, "\n".join(lines), fontsize=12.5, family="monospace", va="center",
         bbox=dict(fc="white", ec="gray"))
viz.save(fig, FIG / "poi_route.png")
