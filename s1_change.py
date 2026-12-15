"""S1: "the site changes daily" - explore stage 1 and stage 3, align the new run to the saved stage-1 memory, show what changed."""
import json
import math

import numpy as np
from scipy import ndimage as ndi
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

import explore as ex
import planlib as pl
import site_world as sw
import viz
from common import OUT, FIG

MEM = OUT / "site_memory"


def explore_stage(stage):
    grid, free, _ = sw.build_site(stage)
    E = ex.Explorer(grid, free, sw.GATE_BASE)
    E.reach = E.reachable_truth()
    E.run(snap_every=10 ** 9)
    print(f"  stage {stage}: mapped {100 * E.mapped_fraction():.1f}%")
    plan = ex.plan_patrol_on_learned_map(E)
    pxy = pl.cells_to_xy(grid, plan["path_cells"])
    vps = np.array([grid.g2w(*v) for v in plan["viewpoints"]])
    ex.save_memory(E, plan, MEM / f"construction_site_stage{stage}", pxy, vps, dict(site=f"stage{stage}"))
    return grid, free, E


def transform_map(K, res, dx, dy, dth_deg, about):
    """rigid transform of a label map (nearest neighbour): new(p) = R(old - about) + about + t"""
    th = math.radians(dth_deg)
    Rm = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    # map arrays are [row=y, col=x]; work in (row, col) = (y, x)
    ab = np.array([about[1], about[0]]) / res
    t = np.array([dy, dx]) / res
    Rrc = np.array([[Rm[1, 1], Rm[1, 0]], [Rm[0, 1], Rm[0, 0]]])
    inv = np.linalg.inv(Rrc)
    off = ab - inv @ (ab + t)
    return ndi.affine_transform(K.astype(np.float32), inv, offset=off, order=0, cval=-1, mode="constant").astype(np.int8)


def align(K_ref, K_new, res, search=(0.8, 3.0)):
    """find (dx, dy, dth) moving K_new onto K_ref by chamfer matching of obstacle cells (coarse -> fine)."""
    dt_ref = ndi.distance_transform_edt(K_ref != ex.OCC) * res
    pts = np.argwhere(K_new == ex.OCC)
    pts = pts[:: max(1, len(pts) // 6000)]
    xy = np.c_[(pts[:, 1] + 0.5) * res, (pts[:, 0] + 0.5) * res]
    cen = np.array([20.0, 15.0])

    def cost(dx, dy, dth):
        th = math.radians(dth)
        Rm = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        q = (xy - cen) @ Rm.T + cen + [dx, dy]
        r = np.clip((q[:, 1] / res).astype(int), 0, K_ref.shape[0] - 1)
        c = np.clip((q[:, 0] / res).astype(int), 0, K_ref.shape[1] - 1)
        return np.minimum(dt_ref[r, c], 1.0).mean()

    best = (0, 0, 0); bc = cost(*best)
    for rng_xy, rng_th, st_xy, st_th in [(search[0], search[1], 0.2, 1.0), (0.2, 1.0, 0.05, 0.25)]:
        c0 = best
        for dth in np.arange(c0[2] - rng_th, c0[2] + rng_th + 1e-9, st_th):
            for dx in np.arange(c0[0] - rng_xy, c0[0] + rng_xy + 1e-9, st_xy):
                for dy in np.arange(c0[1] - rng_xy, c0[1] + rng_xy + 1e-9, st_xy):
                    c = cost(dx, dy, dth)
                    if c < bc:
                        bc, best = c, (dx, dy, dth)
    return best, bc


def components(mask, min_cells):
    lab, n = ndi.label(mask, structure=np.ones((3, 3)))
    sizes = ndi.sum(mask, lab, range(1, n + 1))
    return np.isin(lab, 1 + np.flatnonzero(sizes >= min_cells))


def main():
    print("S1: exploring stage 1 (saved as memory) and stage 3 (new day)")
    g1, f1, E1 = explore_stage(1)
    g3, f3, E3 = explore_stage(3)
    res = g1.res
    K1, K3 = E1.K, E3.K

    # simulate an imperfect start pose on day 2 and recover it by alignment
    err = (0.40, -0.30, 1.5)
    K3_shifted = transform_map(K3, res, *err, about=(20.0, 15.0))
    est, c = align(K1, K3_shifted, res)
    print(f"  injected start-pose error dx={err[0]}, dy={err[1]}, dth={err[2]} deg; alignment estimate {np.round(est, 2)} (cost {c:.3f} m)")
    # map K3_shifted back with the estimated transform
    K3a = transform_map(K3_shifted, res, *est, about=(20.0, 15.0))
    # unperturbed alignment, for reference (should be ~0)
    est0, _ = align(K1, K3, res)
    print(f"  unperturbed alignment estimate {np.round(est0, 2)}")

    dt1 = ndi.distance_transform_edt(K1 != ex.OCC) * res
    dt3 = ndi.distance_transform_edt(K3a != ex.OCC) * res
    both = (K1 != ex.UNK) & (K3a != ex.UNK)
    new = components(both & (K3a == ex.OCC) & (dt1 > 0.20), 20)          # occupied now, was not (>20 cm away)
    gone = components(both & (K1 == ex.OCC) & (dt3 > 0.20), 20)
    a_new, a_gone = new.sum() * res ** 2, gone.sum() * res ** 2
    # ground-truth change for checking (from the two rasterised layouts, same cells)
    true_new_all = ~f3 & f1                      # occupied on day 2, free on day 1
    true_gone_all = f3 & ~f1
    seen_both = ndi.binary_dilation(both, iterations=2)            # change the robot could observe in both runs
    true_new = true_new_all & seen_both
    true_gone = true_gone_all & seen_both
    tn = true_new.sum() * res ** 2; tg = true_gone.sum() * res ** 2
    unobs = (true_new_all | true_gone_all).sum() * res ** 2 - tn - tg
    near_new = ndi.binary_dilation(true_new, iterations=3)
    hit_new = (new & near_new).sum() / max(new.sum(), 1)            # precision of detected cells
    rec_new = (true_new & ndi.binary_dilation(new, iterations=3)).sum() / max(true_new.sum(), 1)
    hit_gone = (gone & ndi.binary_dilation(true_gone, iterations=3)).sum() / max(gone.sum(), 1)
    print(f"  detected: new obstacles {a_new:.1f} m2, removed obstacles {a_gone:.1f} m2, total changed {a_new + a_gone:.1f} m2")
    print(f"  true change observable in both runs: new {tn:.1f} m2, removed {tg:.1f} m2 (plus {unobs:.1f} m2 of change nobody saw)")
    print(f"  new-obstacle detection precision {100 * hit_new:.0f}%, recall {100 * rec_new:.0f}%")
    m = dict(detected_new_m2=a_new, detected_removed_m2=a_gone, detected_total_m2=a_new + a_gone,
             true_new_m2=tn, true_removed_m2=tg, unobservable_change_m2=unobs, injected_error=err,
             recovered=list(map(float, est)), recall_new=float(rec_new),
             precision_new=float(hit_new), precision_removed=float(hit_gone),
             stage1_explore_m=E1.dist, stage3_explore_m=E3.dist)
    json.dump(m, open(OUT / "metrics_s1.json", "w"), indent=1)

    # ---- figure -----------------------------------------------------------------------------------
    lost = (K1 == ex.FREE) & (K3a == ex.UNK)                    # was mapped free on day 1, not reachable/seen on day 2
    lost = ndi.binary_dilation(ndi.binary_erosion(lost, iterations=4), iterations=4) & lost   # drop thin warp-edge slivers
    lost = components(lost, 50)
    a_lost = lost.sum() * res ** 2
    print(f"  previously mapped free space that day 2 could not reach/see: {a_lost:.0f} m2")
    m_extra = dict(lost_free_space_m2=float(a_lost))
    fig, axs = viz.new_fig("Map change detection: day 1 memory vs day 2 exploration (stage 1 -> stage 3)", nax=2)
    plt.close(fig)
    fig = plt.figure(figsize=(19.2, 10.8))
    fig.suptitle("Map change detection: day 1 memory vs day 2 exploration (stage 1 -> stage 3)", fontsize=26, fontweight="bold", y=0.975)
    gs = fig.add_gridspec(2, 2, left=0.05, right=0.98, top=0.91, bottom=0.07, hspace=0.25, wspace=0.12)
    a0, a1, a2, a3 = (fig.add_subplot(gs[i, j]) for i in range(2) for j in range(2))
    for ax, K, t in [(a0, K1, "Day 1: saved memory (stage 1)"), (a1, K3a, "Day 2: new exploration, aligned (stage 3)")]:
        viz.show(ax, viz.world_rgb(g1, None, K), g1)
        ax.set_title(t, fontsize=17)
    img = np.ones(g1.shape + (3,))
    img[(K1 == ex.FREE) & both] = (0.88, 0.88, 0.88)
    img[(K1 == ex.OCC) & both] = (0.45, 0.45, 0.45)
    img[lost] = (1.0, 0.85, 0.5)
    img[ndi.binary_dilation(new, iterations=2)] = (0.85, 0.1, 0.1)
    img[ndi.binary_dilation(gone, iterations=2)] = (0.1, 0.35, 0.9)
    viz.show(a2, img, g1)
    a2.set_title("Changes", fontsize=17)
    a3.axis("off")
    a3.legend(handles=[Patch(fc=(0.85, 0.1, 0.1), label=f"NEW obstacles {a_new:.1f} m$^2$ (walls built)"),
                       Patch(fc=(0.1, 0.35, 0.9), label=f"REMOVED {a_gone:.1f} m$^2$"),
                       Patch(fc=(1.0, 0.85, 0.5), label=f"free on day 1, now blocked (scaffolding) or unseen {a_lost:.0f} m$^2$"),
                       Patch(fc=(0.45, 0.45, 0.45), label="unchanged obstacle")],
              loc="lower left", bbox_to_anchor=(0.0, -0.19), fontsize=13, title="Changes panel legend", title_fontsize=13)
    a3.text(0, 1.0,
            f"Day-2 start pose deliberately offset by\n  ({err[0]:+.2f}, {err[1]:+.2f}) m and {err[2]:+.1f} deg.\n"
            f"Chamfer alignment found the correction\n  ({est[0]:+.2f}, {est[1]:+.2f}) m and {est[2]:+.2f} deg.\n"
            f"(aligning the un-offset run: {est0[0]:+.2f}, {est0[1]:+.2f} m, {est0[2]:+.2f} deg)\n\n"
            f"Detected changed area : {a_new + a_gone:.1f} m$^2$\n  new obstacles       {a_new:.1f} m$^2$\n  removed obstacles   {a_gone:.1f} m$^2$\n"
            f"Observable true change: {tn + tg:.1f} m$^2$ ({100 * rec_new:.0f}% of new\n  obstacle cells found, {100 * hit_new:.0f}% precision)\n"
            f"Day-1 free, now blocked : {a_lost:.0f} m$^2$ (scaffold band)\n"
            f"Not visible from outside: {unobs:.0f} m$^2$ of change",
            fontsize=12.5, family="monospace", va="top")
    viz.save(fig, FIG / "change_detection.png")
    m.update(m_extra)
    json.dump(m, open(OUT / "metrics_s1.json", "w"), indent=1)


if __name__ == "__main__":
    main()
