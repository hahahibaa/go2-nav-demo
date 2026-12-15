"""C2 figures: map top view, two-floor side view, KISS-ICP vs leg-odometry comparison (+ metrics)."""
import json
import numpy as np
import open3d as o3d
from scipy import ndimage as ndi
from scipy.spatial.transform import Rotation as R
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import viz
from common import OUT, FIG, LIDAR_HEIGHT_ABOVE_FLOOR

pts = np.asarray(o3d.io.read_point_cloud(str(OUT / "civil_map.ply")).points).astype(np.float32)
P = np.load(OUT / "poses.npz")
O = np.load(OUT / "odom.npz")
poses, st = P["poses"], P["stamps"]
# map frame = gravity-aligned lidar frame at t0 (c2_slam.py); z of the start floor = 0
kiss_xyz = poses[:, :3, 3].copy()
kiss_lid = kiss_xyz.copy(); kiss_lid[:, 2] += LIDAR_HEIGHT_ABOVE_FLOOR
floor_h = kiss_xyz[:, 2].copy()
YAW_MOUNT = np.radians(90.95)

# ---- leg odometry sampled at the scan times, relative to the first pose --------------------------------
ot, op, oq = O["t"], O["p"], O["q"]
ii = np.clip(np.searchsorted(ot, st), 0, len(ot) - 1)
R0 = R.from_quat(oq[ii])[0]
odom_xyz = R0.inv().apply(op[ii] - op[ii[0]])                    # in the start base_link frame
odom_xyz = R.from_euler("z", -YAW_MOUNT).apply(odom_xyz)          # -> lidar/map frame


def length(x, smooth=10):
    x = ndi.uniform_filter1d(x, smooth, axis=0, mode="nearest") if smooth else x
    return float(np.linalg.norm(np.diff(x, axis=0), axis=1).sum())


m = dict(kiss_len_raw=length(kiss_xyz, 0), kiss_len=length(kiss_xyz), kiss_len_xy=length(kiss_xyz[:, :2]),
         odom_len=length(odom_xyz), odom_len_xy=length(odom_xyz[:, :2]))
m["end_gap_kiss_vs_odom"] = float(np.linalg.norm(kiss_xyz[-1] - odom_xyz[-1]))
m["end_gap_kiss_vs_odom_xy"] = float(np.linalg.norm(kiss_xyz[-1, :2] - odom_xyz[-1, :2]))
m["kiss_start_end"] = float(np.linalg.norm(kiss_xyz[-1] - kiss_xyz[0]))
m["odom_start_end"] = float(np.linalg.norm(odom_xyz[-1] - odom_xyz[0]))
m["kiss_start_end_xy"] = float(np.linalg.norm(kiss_xyz[-1, :2] - kiss_xyz[0, :2]))
m["odom_start_end_xy"] = float(np.linalg.norm(odom_xyz[-1, :2] - odom_xyz[0, :2]))
m["kiss_extent_x"] = float(np.ptp(kiss_xyz[:, 0])); m["odom_extent_x"] = float(np.ptp(odom_xyz[:, 0]))
fm = json.load(open(OUT / "floor_meta.json"))
m["stairs_rises"] = [s["rise"] for s in fm["stairs"]]
json.dump(m, open(OUT / "metrics_c2.json", "w"), indent=1)
print(json.dumps(m, indent=1))

# ---- rotate so building walls are axis aligned (same theta as c3) --------------------------------------
th = np.radians(fm["theta_deg"]); Rm = np.array([[np.cos(th), np.sin(th)], [-np.sin(th), np.cos(th)]])
pts[:, :2] = pts[:, :2] @ Rm.T
kiss_xyz[:, :2] = kiss_xyz[:, :2] @ Rm.T
odom_xyz[:, :2] = odom_xyz[:, :2] @ Rm.T
Gl, Gu = fm["G_lower"], fm["G_upper"]
rng = np.random.default_rng(0)

# ---- 1. top views, coloured by height above the floor ----------------------------------------------------
fig, axs = viz.new_fig("LiDAR-only SLAM map (KISS-ICP): top view coloured by height above floor", nax=2)
fig.subplots_adjust(left=0.05, right=0.93, top=0.86, bottom=0.12, wspace=0.14)
for ax, (name, G, sel) in zip(axs, [("lower floor", Gl, floor_h < 1.3), ("upper floor", Gu, floor_h > 3.4)]):
    z = pts[:, 2] - G
    q = pts[(z > 0.05) & (z < 2.5)]
    q = q[rng.permutation(len(q))[:1000000]]
    q = q[np.argsort(q[:, 2])]
    sc = ax.scatter(q[:, 0], q[:, 1], c=q[:, 2] - G, s=0.5, cmap="turbo", vmin=0, vmax=2.5, rasterized=True)
    ax.plot(kiss_xyz[sel, 0], kiss_xyz[sel, 1], ".", color="k", ms=1.5, label="KISS-ICP trajectory on this floor")
    ax.plot(0, 0, "*", color="gold", ms=22, mec="k", label="start", zorder=10)
    tx, ty = kiss_xyz[:, 0], kiss_xyz[:, 1]
    ax.set_xlim(tx.min() - 9, tx.max() + 9); ax.set_ylim(ty.min() - 9, ty.max() + 9)
    ax.set_aspect("equal"); ax.set_title(name, fontsize=18); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.legend(loc="lower left", fontsize=11)
cax = fig.add_axes([0.95, 0.22, 0.012, 0.55])
fig.colorbar(sc, cax=cax).set_label("height above floor [m]", fontsize=15)
viz.save(fig, FIG / "map_topview.png")

# ---- 2. side view -----------------------------------------------------------------------------------------
fig, ax = viz.new_fig("Side view: two floors linked by stairs", h=8)
fig.subplots_adjust(left=0.06, right=0.97, top=0.92, bottom=0.20)
s = pts[rng.permutation(len(pts))[:1500000]]
s = s[(s[:, 2] > -2) & (s[:, 2] < 9)]
sc = ax.scatter(s[:, 0], s[:, 2], c=s[:, 2], s=0.4, cmap="turbo", rasterized=True)
ax.plot(kiss_xyz[:, 0], kiss_lid[:, 2], "-", color="k", lw=1.5, label="robot (lidar) trajectory")
ax.axhline(Gl, color="k", ls="--", lw=1); ax.axhline(Gu, color="k", ls="--", lw=1)
xm = s[:, 0].max()
ax.annotate("", xy=(xm + 1, Gu), xytext=(xm + 1, Gl), arrowprops=dict(arrowstyle="<->", lw=2))
ax.text(xm + 1.5, (Gl + Gu) / 2, f"{Gu - Gl:.2f} m", fontsize=18, va="center", fontweight="bold")
ax.text(-24, Gl - 0.9, f"lower floor z = {Gl:.2f} m", fontsize=14)
ax.text(-24, Gu + 0.3, f"upper floor z = {Gu:.2f} m", fontsize=14)
ax.set_xlim(-26, xm + 8); ax.set_ylim(-2, 9)
ax.set_xlabel("x [m]"); ax.set_ylabel("height above start floor [m]  (vertical scale stretched)")
ax.legend(loc="upper center", fontsize=13)
fig.text(0.06, 0.03, f"Floor spacing, two ways: {Gu - Gl:.2f} m = difference of the plateau-average floor heights (arrow);  "
         f"stairs A up {fm['stairs'][0]['rise']:+.2f} m, stairs B down {fm['stairs'][1]['rise']:+.2f} m = plateau-to-plateau rise of each flight.\n"
         "README says 3.6 m. The numbers differ because KISS-ICP drifts vertically by about 0.3 m per corridor (no loop closure);\n"
         "treat the spacing as 3.3 to 4.0 m, not as a survey.", fontsize=13.5, va="bottom",
         bbox=dict(fc="white", ec="gray"))
viz.save(fig, FIG / "map_sideview.png")

# ---- 3. trajectory comparison ------------------------------------------------------------------------------
fig, axs = viz.new_fig("KISS-ICP (LiDAR) vs leg odometry (/odom), start poses aligned", nax=2, vertical=True,
                       gridspec_kw=dict(height_ratios=[1.35, 1]))
fig.subplots_adjust(left=0.07, right=0.97, top=0.88, bottom=0.07, hspace=0.32)
ax = axs[0]
ax.plot(odom_xyz[:, 0], odom_xyz[:, 1], "-", color="tab:red", lw=2, label=f"leg odometry ({m['odom_len']:.0f} m)")
ax.plot(kiss_xyz[:, 0], kiss_xyz[:, 1], "-", color="tab:blue", lw=2, label=f"KISS-ICP ({m['kiss_len']:.0f} m incl. stairs)")
ax.plot(0, 0, "*", color="gold", ms=24, mec="k", label="start", zorder=10)
ax.plot(*odom_xyz[-1, :2], "o", color="tab:red", ms=14, mec="k", label=f"odom end: {m['odom_start_end_xy']:.1f} m from start")
ax.plot(*kiss_xyz[-1, :2], "o", color="tab:blue", ms=14, mec="k", label=f"KISS end: {m['kiss_start_end_xy']:.1f} m from start")
ax.set_aspect("equal"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.legend(fontsize=12, loc="lower center", ncol=3)
ax.set_title(f"top view: end points {m['end_gap_kiss_vs_odom_xy']:.1f} m apart; corridor length {m['kiss_extent_x']:.0f} m (KISS) vs {m['odom_extent_x']:.0f} m (odom)", fontsize=16)
ax = axs[1]
tt = st - st[0]
ax.plot(tt, floor_h, color="tab:blue", lw=2, label="KISS-ICP floor height")
ax.plot(tt, odom_xyz[:, 2], color="tab:red", lw=2, label="leg odometry z (does not see the stairs)")
ax.set_xlabel("time [s]"); ax.set_ylabel("height [m]"); ax.legend(fontsize=13, loc="upper left")
ax.set_title("height over time: up the stairs at ~110 s, down at ~210 s", fontsize=16)
viz.save(fig, FIG / "trajectory_comparison.png")
