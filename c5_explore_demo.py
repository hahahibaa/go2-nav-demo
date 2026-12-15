"""C5: unknown-site exploration in 2-D, then the robot's own patrol on the map it built, then persistent memory.

Same code, same parameters, three different worlds:
  lower_floor / upper_floor  - floor plans built from the real Go2 LiDAR data (c3)
  construction_site          - the procedural site from site_metadata_stage2.json (objects only)
usage: python c5_explore_demo.py [world ...]
"""
import json
import sys
import time

import imageio
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import explore as ex
import planlib as pl
import site_world as sw
import viz
from common import OUT, FIG

MEM = OUT / "site_memory"
VID = OUT / "videos"
VID.mkdir(exist_ok=True)


def load_floor(name):
    z = np.load(OUT / f"floor_{name}_plan.npz")
    grid = pl.Grid(float(z["res"]), tuple(z["origin"]), z["free"].shape)
    return grid, z["free"], tuple(z["base_xy"])


def load_site():
    grid, free, _ = sw.build_site(2)
    return grid, free, sw.GATE_BASE


WORLDS = {"lower_floor": lambda: load_floor("lower"),
          "upper_floor": lambda: load_floor("upper"),
          "construction_site": load_site}
NICE = {"lower_floor": "Real lower floor (Go2 LiDAR map)", "upper_floor": "Real upper floor (Go2 LiDAR map)",
        "construction_site": "Construction site (stage 2 layout)"}


def crop_limits(grid, free, m=1.0):
    rr, cc = np.nonzero(free)
    x0, y0 = grid.g2w(rr.min(), cc.min()); x1, y1 = grid.g2w(rr.max(), cc.max())
    return x0 - m, x1 + m, y0 - m, y1 + m


# ------------------------------------------------------------------------------------------------
def render_state(ax_img, K, truth_free, grid):
    return viz.world_rgb(grid, truth_free, K)


def make_video_and_png(name, E, plan, patrol_xy, vps_xy, metrics, mp4_path, png_path):
    grid, truth_free = E.grid, E.truth_free
    lim = crop_limits(grid, truth_free)
    snaps = E.snaps
    ns, npat = 150, 90
    sel = np.linspace(0, len(snaps) - 1, ns).astype(int)
    pidx = np.linspace(0, len(patrol_xy) - 1, npat).astype(int)

    fig, ax = plt.subplots(figsize=(12.8, 7.2))
    fig.subplots_adjust(left=0.07, right=0.98, top=0.90, bottom=0.08)
    im = ax.imshow(viz.world_rgb(grid, truth_free, None), origin="lower", extent=grid.extent(),
                   interpolation="nearest")
    ax.set_xlim(lim[0], lim[1]); ax.set_ylim(lim[2], lim[3]); ax.set_aspect("equal")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    traj_l, = ax.plot([], [], "-", color="tab:blue", lw=1.6, label="path driven")
    fr_s = ax.scatter([], [], s=45, c="tab:orange", edgecolors="k", zorder=5, label="frontiers")
    pat_l, = ax.plot([], [], "-", color="limegreen", lw=2.5, label="own patrol path", zorder=6)
    vp_s = ax.scatter([], [], s=40, c="crimson", marker="D", zorder=7, label="viewpoints")
    rob, = ax.plot([], [], "o", color="red", ms=11, mec="k", zorder=8, label="robot")
    ax.plot(*E.base_xy, "*", color="gold", ms=20, mec="k", zorder=9, label="base")
    ax.legend(loc="upper right", fontsize=11, framealpha=0.9)
    title = ax.set_title("", fontsize=18, fontweight="bold")
    txt = ax.text(0.01, 0.01, "", transform=ax.transAxes, fontsize=13, va="bottom",
                  bbox=dict(fc="white", alpha=0.85, ec="gray"))
    traj = np.array(E.traj)

    w = imageio.get_writer(str(mp4_path), fps=15, codec="libx264", macro_block_size=1,
                           ffmpeg_params=["-preset", "veryfast", "-pix_fmt", "yuv420p", "-crf", "20"])
    for k, si in enumerate(sel):
        step, K, pos, fxy, tl = snaps[si]
        im.set_data(viz.world_rgb(grid, truth_free, K))
        traj_l.set_data(traj[:tl, 0], traj[:tl, 1])
        fr_s.set_offsets(fxy if len(fxy) else np.zeros((0, 2)))
        rob.set_data([pos[0]], [pos[1]])
        mapped = ((K == 0) & E.reach).sum() / E.reach.sum()
        title.set_text(f"{NICE[name]}: EXPLORING an unknown site (no prior map)")
        txt.set_text(f"driven {pl.path_length(traj[:tl]):.0f} m   mapped {100 * mapped:.0f}% of reachable area")
        fig.canvas.draw()
        w.append_data(np.asarray(fig.canvas.buffer_rgba())[..., :3])
    # phase 2: patrol planned on the map it built
    K = E.K
    im.set_data(viz.world_rgb(grid, truth_free, K))
    fr_s.set_offsets(np.zeros((0, 2)))
    vp_s.set_offsets(vps_xy)
    title.set_text(f"{NICE[name]}: PATROL planned on its own map (view coverage + TSP)")
    for j in list(pidx) + [pidx[-1]] * 20:
        pat_l.set_data(patrol_xy[:j + 1, 0], patrol_xy[:j + 1, 1])
        rob.set_data([patrol_xy[j, 0]], [patrol_xy[j, 1]])
        txt.set_text(f"patrol {metrics['patrol_len']:.0f} m / {metrics['patrol_min']:.1f} min   "
                     f"{metrics['n_vp']} viewpoints   {100 * metrics['seen_true']:.0f}% seen")
        fig.canvas.draw()
        w.append_data(np.asarray(fig.canvas.buffer_rgba())[..., :3])
    w.close()
    plt.close(fig)
    print("saved", mp4_path)

    # ---- final-frame PNG, 1920x1080 --------------------------------------------------------------
    fig, ax = viz.new_fig(f"{NICE[name]}: what the robot learned, then planned (no prior map)")
    fig.subplots_adjust(left=0.06, right=0.985, top=0.92, bottom=0.07)
    ax.imshow(viz.world_rgb(grid, truth_free, E.K), origin="lower", extent=grid.extent(), interpolation="nearest")
    ax.plot(traj[:, 0], traj[:, 1], "-", color="tab:blue", lw=1.5, label="exploration path (driven)")
    ax.plot(patrol_xy[:, 0], patrol_xy[:, 1], "-", color="limegreen", lw=2.8, label="own patrol path")
    for i, (x, y) in enumerate(vps_xy):
        ax.plot(x, y, "D", color="crimson", ms=8, mec="k")
        ax.text(x + 0.15, y + 0.15, str(i + 1), fontsize=10, color="darkred", fontweight="bold")
    # remaining frontiers (should be none)
    ax.plot(*E.base_xy, "*", color="gold", ms=26, mec="k", label="base", zorder=10)
    ax.set_xlim(lim[0], lim[1]); ax.set_ylim(lim[2], lim[3]); ax.set_aspect("equal")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    from matplotlib.patches import Patch
    h, l = ax.get_legend_handles_labels()
    h += [Patch(fc=(0.82, 0.82, 0.82), label="true world (faded, never given to robot)"),
          Patch(fc=(0.78, 0.90, 1.0), label="learned free space"), Patch(fc="k", label="learned obstacles")]
    fig.subplots_adjust(left=0.06, right=0.74, top=0.92, bottom=0.07)
    ax.legend(handles=h, loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=13, framealpha=0.95)
    fig.text(0.755, 0.12,
             f"EXPLORATION\n  distance  {metrics['explore_m']:.0f} m  ({metrics['explore_min']:.1f} min)\n"
             f"  mapped    {100 * metrics['mapped']:.1f}% of reachable area\n\n"
             f"OWN PATROL (on learned map)\n  length    {metrics['patrol_len']:.0f} m  ({metrics['patrol_min']:.1f} min)\n"
             f"  viewpoints {metrics['n_vp']}\n  area seen {100 * metrics['seen_true']:.1f}%\n\n"
             f"NEXT VISIT (memory)\n  saves {metrics['saved_min']:.1f} min of exploration",
             fontsize=14, family="monospace", va="bottom", bbox=dict(fc="white", ec="gray", alpha=0.95))
    viz.save(fig, png_path)


def run_world(name):
    grid, truth_free, base_xy = WORLDS[name]()
    print(f"== {name}: grid {grid.shape} res {grid.res}, free {truth_free.sum() * grid.res ** 2:.0f} m2, base {np.round(base_xy, 2)}")
    E = ex.Explorer(grid, truth_free, base_xy)
    E.reach = E.reachable_truth()
    E.run()
    mapped = E.mapped_fraction()
    print(f"  mapped {100 * mapped:.1f}% of the reachable area")
    plan = ex.plan_patrol_on_learned_map(E)
    path_xy = pl.cells_to_xy(grid, plan["path_cells"])
    vps_xy = np.array([grid.g2w(*v) for v in plan["viewpoints"]])
    plen = pl.path_length(path_xy)
    seen_true, _ = pl.coverage_of_path(grid, E.reach, path_xy)
    free_learned = E.K == ex.FREE
    seen_learned, _ = pl.coverage_of_path(grid, free_learned, path_xy)
    area = E.reach.sum() * grid.res ** 2
    metrics = dict(world=name, free_area_m2=area, explore_m=E.dist, explore_min=E.dist / pl.SPEED / 60,
                   mapped=mapped, patrol_len=plen, patrol_min=plen / pl.SPEED / 60, n_vp=len(vps_xy),
                   seen_true=seen_true, seen_learned=seen_learned)
    # ---- persistent memory: run 2 loads the map + patrol and skips exploration ------------------------
    folder = MEM / name
    ex.save_memory(E, plan, folder, path_xy, vps_xy, dict(site=name, res=grid.res, origin=list(grid.origin)))
    K2, res2, org2, meta2, path2, vps2 = ex.load_memory(folder)
    assert np.array_equal(K2, E.K)
    grid2 = pl.Grid(res2, org2, K2.shape)
    nav_truth = pl.navigable(truth_free, ~truth_free, grid.res, 0.25)
    pts = [grid2.w2g(*p) for p in pl.resample(path2, 0.2)]
    clear = np.mean([nav_truth[p] for p in pts])
    seen2, _ = pl.coverage_of_path(grid2, E.reach, path2)
    run1 = (E.dist + plen) / pl.SPEED / 60
    run2 = plen / pl.SPEED / 60
    metrics.update(run1_min=run1, run2_min=run2, saved_min=run1 - run2, run2_seen=seen2, run2_clear=float(clear))
    print(f"  patrol {plen:.0f} m, {len(vps_xy)} viewpoints, seen {100 * seen_true:.1f}% (of true reachable), "
          f"{100 * seen_learned:.1f}% (of learned map)")
    print(f"  run 1 (explore+patrol) {run1:.1f} min  |  run 2 (memory) {run2:.1f} min  |  saved {run1 - run2:.1f} min "
          f"| run-2 path inside true free space {100 * clear:.1f}%  seen {100 * seen2:.1f}%")
    make_video_and_png(name, E, plan, path_xy, vps_xy, metrics, VID / f"{name}_exploration.mp4", FIG / f"{name}_final.png")
    json.dump(metrics, open(OUT / f"metrics_c5_{name}.json", "w"), indent=1)
    np.savez_compressed(OUT / f"c5_{name}_state.npz", K=E.K, traj=np.array(E.traj), patrol=path_xy, vps=vps_xy,
                        res=grid.res, origin=np.array(grid.origin), base=np.array(base_xy))
    return metrics


if __name__ == "__main__":
    names = sys.argv[1:] or list(WORLDS)
    allm = [run_world(n) for n in names]
