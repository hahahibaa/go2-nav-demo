"""C4: the robot plans its OWN patrol on each real floor plan (no hand-given coordinates).

view coverage (greedy set cover of what must be *seen*) -> TSP ordering (geodesic distances) -> A* paths,
compared with a classic lawnmower path and with the human-driven recording.
"""
import json

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import planlib as pl
import viz
from common import OUT, FIG

meta = json.load(open(OUT / "floor_meta.json"))
traj = np.load(OUT / "traj_aligned.npz")
HUMAN_LEN = {"lower": meta["summary"]["lower"]["traj_len"], "upper": meta["summary"]["upper"]["traj_len"]}
README_LEN = {"lower": 55.5, "upper": 47.3}
ST = {s["kind"]: s for s in meta["stairs"]}


def load(name):
    z = np.load(OUT / f"floor_{name}_plan.npz")
    grid = pl.Grid(float(z["res"]), tuple(z["origin"]), z["free"].shape)
    return grid, z["free"], z["occ"], z["base_xy"], z["stairs_a"], z["human_xy"], z["stairs_b"]


def lim(grid, free, m=1.0):
    rr, cc = np.nonzero(free)
    x0, y0 = grid.g2w(rr.min(), cc.min()); x1, y1 = grid.g2w(rr.max(), cc.max())
    return x0 - m, x1 + m, y0 - m, y1 + m


def draw_plan(ax, grid, free, occ, seen=None, L=None, insp=None):
    rgb = np.full(grid.shape + (3,), 0.95)
    rgb[free] = (0.80, 0.90, 1.0)
    if insp is not None:
        rgb[free & ~insp] = (0.96, 0.86, 0.62)           # cannot be seen from anywhere the robot can stand
    if seen is not None:
        rgb[free & seen] = (0.72, 0.93, 0.72)
        rgb[free & ~seen] = (1.0, 0.72, 0.68)
    rgb[occ] = (0.05, 0.05, 0.05)
    ax.imshow(rgb, origin="lower", extent=grid.extent(), interpolation="nearest")
    if L:
        ax.set_xlim(L[0], L[1]); ax.set_ylim(L[2], L[3])
    ax.set_aspect("equal"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")


def numbered(ax, grid, vps, color="crimson", fs=10):
    for i, (r, c) in enumerate(vps):
        x, y = grid.g2w(r, c)
        ax.plot(x, y, "D", color=color, ms=8, mec="k", zorder=6)
        ax.text(x + 0.12, y + 0.12, str(i + 1), fontsize=fs, color="darkred", fontweight="bold", zorder=7)


results = {}
plans = {}
INSP = {}
for name in ("lower", "upper"):
    grid, free, occ, base_xy, st_xy, human_xy, stb_xy = load(name)
    anchor = tuple(base_xy) if name == "lower" else tuple(st_xy)       # upper floor starts where the stairs arrive
    anchor_rc = grid.w2g(*anchor)
    area = free.sum() * grid.res ** 2
    print(f"[{name}] free area {area:.0f} m2")
    # 1. view-planned patrol (closed tour from the anchor)
    plan = pl.plan_view_patrol(free, occ, grid.res, anchor_rc)
    pxy = pl.cells_to_xy(grid, plan["path_cells"])
    insp = plan["inspectable"]            # free cells that at least one navigable position can see
    INSP[name] = insp
    cov, seen = pl.coverage_of_path(grid, insp, pxy)
    cov_all, _ = pl.coverage_of_path(grid, free, pxy)
    plen = pl.path_length(pxy)
    # 2. lawnmower
    lm = pl.plan_lawnmower(free, occ, grid.res, anchor_rc)
    lxy = pl.cells_to_xy(grid, lm["path_cells"])
    lcov, lseen = pl.coverage_of_path(grid, insp, lxy)
    # 3. human drive
    hidx = np.load(OUT / f"floor_{name}_plan.npz")["human_idx"]       # the recording visits this floor in 2 separate runs
    segs = np.split(human_xy, np.flatnonzero(np.diff(hidx) > 3) + 1)
    hseen = np.zeros(free.shape, bool)
    for sg in segs:
        hseen |= pl.seen_by_path(insp, ~free, pl.poses_along(grid, sg), pl.SENSE_RANGE, grid.res)
    hcov = float(hseen.sum() / insp.sum())
    human_plot = np.vstack([np.vstack([sg, [np.nan, np.nan]]) for sg in segs])
    res = dict(area=area, inspectable_area=insp.sum() * grid.res ** 2, seen_of_all_free=cov_all,
               vp=len(plan["viewpoints"]), patrol_len=plen, patrol_min=plen / pl.SPEED / 60, seen=cov,
               lawn_len=pl.path_length(lxy), lawn_min=pl.path_length(lxy) / pl.SPEED / 60, lawn_seen=lcov,
               human_len=HUMAN_LEN[name], human_min=HUMAN_LEN[name] / pl.SPEED / 60, human_seen=hcov,
               readme_len=README_LEN[name])
    results[name] = res
    plans[name] = (grid, free, occ, plan, pxy, lxy, human_xy, seen, lseen, hseen, anchor, st_xy, stb_xy)
    print("  ", {k: round(v, 3) for k, v in res.items()})
    np.savez_compressed(OUT / f"patrol_{name}.npz", path=pxy, vps=np.array([grid.g2w(*v) for v in plan["viewpoints"]]),
                        lawn=lxy)

    # ---- figure: the robot's own patrol ---------------------------------------------------------------
    fig, ax = viz.new_fig(f"Own patrol plan - {name} floor: viewpoints in visiting order (view coverage + TSP)")
    fig.subplots_adjust(left=0.065, right=0.98, top=0.92, bottom=0.30)
    draw_plan(ax, grid, free, occ, seen, lim(grid, free), insp)
    ax.plot(*pxy.T, "-", color="tab:blue", lw=2.2, zorder=5, label="patrol path (A* + smoothing)")
    numbered(ax, grid, plan["viewpoints"])
    ax.plot(*anchor, "*", color="gold", ms=28, mec="k", zorder=10, label="base" if name == "lower" else "start (stairs exit)")
    ax.plot(*st_xy, "^", color="limegreen", ms=16, mec="k", zorder=9,
            label="stairs A (up)" if name == "lower" else "stairs A (arrive)")
    ax.plot(*stb_xy, "v", color="orange", ms=16, mec="k", zorder=9,
            label="stairs B (down arrives)" if name == "lower" else "stairs B (leave)")
    from matplotlib.patches import Patch
    h, l = ax.get_legend_handles_labels()
    h += [Patch(fc=(0.72, 0.93, 0.72), label="seen"), Patch(fc=(1.0, 0.72, 0.68), label="not seen"),
          Patch(fc=(0.96, 0.86, 0.62), label="not inspectable (slivers)"), Patch(fc="k", label="obstacle")]
    ax.legend(handles=h, loc="upper center", bbox_to_anchor=(0.5, -0.13), fontsize=13, ncol=5)
    fig.text(0.065, 0.10, f"free floor {area:.0f} m$^2$ (0.10 m planning grid)   viewpoints {res['vp']}   "
             f"path {plen:.0f} m = {res['patrol_min']:.1f} min at 0.6 m/s\n"
             f"seen {100 * cov:.1f}% of inspectable area ({100 * cov_all:.1f}% of all free floor); sensor 360 deg, 6 m, ray-cast",
             fontsize=14, family="monospace", bbox=dict(fc="white", ec="gray"))
    viz.save(fig, FIG / f"patrol_{name}.png")

    # ---- figure: comparison of the three strategies -----------------------------------------------------
    fig, axs = viz.new_fig(f"Who sees more? {name} floor: robot's own plan vs lawnmower vs human drive", nax=3, vertical=True)
    fig.subplots_adjust(left=0.05, right=0.99, top=0.89, bottom=0.05, hspace=0.40)
    items = [("Own view-planned patrol", pxy, seen, cov, plen, "tab:blue"),
             ("Lawnmower (boustrophedon)", lxy, lseen, lcov, res["lawn_len"], "tab:orange"),
             ("Human-driven recording", human_plot, hseen, hcov, HUMAN_LEN[name], "tab:purple")]
    for ax, (t, xy, sn, cv, ln, col) in zip(axs, items):
        draw_plan(ax, grid, free, occ, sn, lim(grid, free), insp)
        ax.plot(*np.asarray(xy).T, "-", color=col, lw=1.8)
        ax.plot(*anchor, "*", color="gold", ms=20, mec="k", zorder=10)
        ax.set_title(f"{t}:  {ln:.0f} m,  {ln / pl.SPEED / 60:.1f} min,  {100 * cv:.1f}% of inspectable area seen", fontsize=16)
    viz.save(fig, FIG / f"compare_{name}.png")


# ---- multi-floor route: lower patrol -> stairs A up -> upper patrol -> stairs B down -> back to base --------
gl, fl, ol, pln_l, pxy_l, *_rest = plans["lower"]
gu, fu, ou, pln_u, pxy_u, *_ = plans["upper"]
base_l, a_lo, b_lo = tuple(load("lower")[3]), tuple(load("lower")[4]), tuple(load("lower")[6])
a_up, b_up = tuple(load("upper")[4]), tuple(load("upper")[6])
len_up, len_down = ST["up"]["length"], ST["down"]["length"]

open_l = pl.plan_view_patrol(fl, ol, gl.res, gl.w2g(*base_l), end_rc=gl.w2g(*a_lo))     # base -> ... -> stairs A
oxy = pl.cells_to_xy(gl, open_l["path_cells"])
cov_open, seen_open = pl.coverage_of_path(gl, INSP["lower"], oxy)
open_u = pl.plan_view_patrol(fu, ou, gu.res, gu.w2g(*a_up), end_rc=gu.w2g(*b_up))       # stairs A -> ... -> stairs B
uxy = pl.cells_to_xy(gu, open_u["path_cells"])
cov_u, seen_u = pl.coverage_of_path(gu, INSP["upper"], uxy)
# stairs B foot -> base along the lower floor
G = pl.NavGraph(open_l["nav"], gl.res)
a = pl.nearest_true(open_l["nav"], gl.w2g(*b_lo)); b = pl.nearest_true(open_l["nav"], gl.w2g(*base_l))
d, pr = G.dijkstra([a])
back_xy = pl.cells_to_xy(gl, pl.smooth_path(open_l["nav"], G.path(pr[0], G.node(a), G.node(b))))
total = pl.path_length(oxy) + len_up + pl.path_length(uxy) + len_down + pl.path_length(back_xy)
route = dict(lower_leg=pl.path_length(oxy), stairs_up=len_up, upper_leg=pl.path_length(uxy), stairs_down=len_down,
             return_leg=pl.path_length(back_xy), total=total, total_min=total / pl.SPEED / 60,
             lower_seen=cov_open, upper_seen=cov_u)
results["route"] = route
print("route", {k: round(v, 2) for k, v in route.items()})

fig, axs = viz.new_fig("Multi-floor patrol: lower floor -> stairs A up -> upper floor -> stairs B down -> base", nax=2, vertical=True)
fig.subplots_adjust(left=0.05, right=0.99, top=0.89, bottom=0.10, hspace=0.38)
ax = axs[0]
draw_plan(ax, gl, fl, ol, seen_open, lim(gl, fl), INSP["lower"])
ax.plot(*oxy.T, "-", color="tab:blue", lw=2.2)
ax.plot(*back_xy.T, "--", color="tab:red", lw=2.2, label="return to base (after stairs B)")
numbered(ax, gl, open_l["viewpoints"], fs=9)
ax.plot(*base_l, "*", color="gold", ms=24, mec="k", zorder=10, label="base (start/end)")
ax.plot(*a_lo, "^", color="limegreen", ms=16, mec="k", zorder=9, label="stairs A (up)")
ax.plot(*b_lo, "v", color="orange", ms=16, mec="k", zorder=9, label="stairs B (down arrives)")
ax.set_title(f"1) lower floor: {pl.path_length(oxy):.0f} m to stairs A, {pl.path_length(back_xy):.0f} m back from B", fontsize=17)
ax.legend(loc="best", fontsize=12)
ax = axs[1]
draw_plan(ax, gu, fu, ou, seen_u, lim(gu, fu), INSP["upper"])
ax.plot(*uxy.T, "-", color="tab:blue", lw=2.2)
numbered(ax, gu, open_u["viewpoints"], fs=9)
ax.plot(*a_up, "^", color="limegreen", ms=16, mec="k", zorder=9, label="stairs A (arrive)")
ax.plot(*b_up, "v", color="orange", ms=16, mec="k", zorder=9, label="stairs B (leave)")
ax.set_title(f"2) upper floor: {pl.path_length(uxy):.0f} m from stairs A to stairs B", fontsize=17)
ax.legend(loc="best", fontsize=12)
fig.text(0.5, 0.012, f"total {total:.0f} m = {route['total_min']:.1f} min at 0.6 m/s   (stairs counted as a known connection: "
         f"{len_up:.1f} m up + {len_down:.1f} m down, measured from the recording)", ha="center", fontsize=15)
viz.save(fig, FIG / "multifloor_route.png")
json.dump(results, open(OUT / "metrics_c4.json", "w"), indent=1)
