"""C3: split the walk into lower floor / stairs / upper floor and build a 2-D occupancy floor plan per floor.

Inputs : out/civil_map.ply, out/poses.npz            (from c2_slam.py)
Outputs: out/floors/floor_{lower,upper}.{pgm,yaml,png}   (Nav2 map_server format, 0.05 m cells)
         out/floor_{lower,upper}_plan.npz                (0.10 m planning grid used by c4/c5)
         out/floor_meta.json, out/traj_aligned.npz

The recorded walk goes: lower floor -> stairs UP (stairs A) -> upper floor -> stairs DOWN (stairs B)
-> lower floor again.  Heights are taken relative to the robot's own floor height (pose z), so the slow
vertical drift of the LiDAR odometry (tens of cm per corridor) does not matter.
"""
import json
import math

import numpy as np
import open3d as o3d
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import planlib as pl
import viz
from common import OUT, FIG, LIDAR_HEIGHT_ABOVE_FLOOR

RES = 0.05
FLOORS = OUT / "floors"
FLOORS.mkdir(exist_ok=True)
LOWER_MAX, UPPER_MIN = 1.3, 3.4          # robot floor height thresholds [m] (stair landings lie in between)

pts = np.asarray(o3d.io.read_point_cloud(str(OUT / "civil_map.ply")).points).astype(np.float32)
P = np.load(OUT / "poses.npz")
lid = P["poses"][:, :3, 3].copy()           # map frame: gravity-aligned lidar frame at t0 (c2_slam.py)
floor_h = lid[:, 2].copy()                  # height of the floor under the robot
lid[:, 2] += LIDAR_HEIGHT_ABOVE_FLOOR
print("map points", len(pts), " poses", len(lid))


# ---- rotate yaw so the building walls are axis aligned ---------------------------------------------------
def wall_angle(points):
    band = points[(points[:, 2] > 0.1) & (points[:, 2] < 1.2)]
    H, xe, ye = np.histogram2d(band[:, 0], band[:, 1], bins=[np.arange(band[:, 0].min(), band[:, 0].max(), 0.1),
                                                              np.arange(band[:, 1].min(), band[:, 1].max(), 0.1)])
    img = (H > 2).astype(float)
    gx, gy = ndi.sobel(img, 0), ndi.sobel(img, 1)
    ang = np.mod(np.arctan2(gy, gx), np.pi / 2)
    hist, edges = np.histogram(ang, bins=90, range=(0, np.pi / 2), weights=np.hypot(gx, gy))
    hist = np.convolve(np.r_[hist[-2:], hist, hist[:2]], np.ones(5) / 5, "same")[2:-2]
    return float(edges[np.argmax(hist)] + np.pi / 360)


theta = wall_angle(pts)
if theta > np.pi / 4:
    theta -= np.pi / 2
print(f"building axes are rotated {math.degrees(theta):.1f} deg from the map frame; aligning")
c, s = math.cos(theta), math.sin(theta)
Rm = np.array([[c, s], [-s, c]])
pts[:, :2] = pts[:, :2] @ Rm.T
lid[:, :2] = lid[:, :2] @ Rm.T

# ---- segmentation by floor height -------------------------------------------------------------------------
cls = np.where(floor_h < LOWER_MAX, 0, np.where(floor_h > UPPER_MIN, 2, 1))     # 0 lower, 1 stairs, 2 upper
idx = np.arange(len(lid))
lid_s = ndi.uniform_filter1d(lid, 10, axis=0, mode="nearest")      # 1 s moving average: removes pose jitter
step3d = np.r_[0, np.linalg.norm(np.diff(lid_s, axis=0), axis=1)]    # (raw KISS poses are ~40% longer from jitter)


def seg_len(mask):
    both = mask & np.r_[False, mask[:-1]]
    return float(step3d[both].sum())


lens = {"lower": seg_len(cls == 0), "upper": seg_len(cls == 2)}
# stairs runs
runs, i = [], 0
while i < len(cls):
    if cls[i] == 1:
        j = i
        while j + 1 < len(cls) and cls[j + 1] == 1:
            j += 1
        if j - i >= 20:
            runs.append((i, j))
        i = j + 1
    else:
        i += 1
stairs_info = []
for a, b in runs:
    a0, b0 = max(a - 1, 0), min(b + 1, len(cls) - 1)
    before = np.median(floor_h[max(a - 100, 0):a]); after = np.median(floor_h[b + 1:b + 101])
    kind = "up" if after > before else "down"
    stairs_info.append(dict(kind=kind, i0=int(a0), i1=int(b0), rise=float(after - before), length=float(step3d[a0 + 1:b0 + 1].sum()),
                            bottom_xy=lid[a0 if kind == "up" else b0, :2].tolist(),
                            top_xy=lid[b0 if kind == "up" else a0, :2].tolist(), t0=float(P["stamps"][a0] - P["stamps"][0]),
                            t1=float(P["stamps"][b0] - P["stamps"][0])))
for sI in stairs_info:
    print(f"stairs {sI['kind']}: rise {sI['rise']:.2f} m, {sI['length']:.1f} m long, t={sI['t0']:.0f}-{sI['t1']:.0f}s")
upper_med = float(np.median(floor_h[cls == 2])); lower_med = float(np.median(floor_h[cls == 0]))
print(f"floor heights (median): lower {lower_med:.2f}, upper {upper_med:.2f} m  (README: 3.6 m apart; plateau drift is why they differ)")
print(f"poses: lower {(cls == 0).sum()}, stairs {(cls == 1).sum()}, upper {(cls == 2).sum()}")
print("trajectory length: lower %.1f m, upper %.1f m, stairs %.1f m, total %.1f m" %
      (lens["lower"], lens["upper"], sum(x["length"] for x in stairs_info), step3d.sum()))
up = [x for x in stairs_info if x["kind"] == "up"][0]
down = [x for x in stairs_info if x["kind"] == "down"][0]


def block_any(a, f):
    H, W = a.shape
    return a[:H // f * f, :W // f * f].reshape(H // f, f, W // f, f).any(axis=(1, 3))


def block_sum(a, f):
    H, W = a.shape
    return a[:H // f * f, :W // f * f].astype(np.int32).reshape(H // f, f, W // f, f).sum(axis=(1, 3))


# stairs markers per floor: (label, xy)
marks = {"lower": [("stairs A: up", up["bottom_xy"]), ("stairs B: down arrives", down["bottom_xy"])],
         "upper": [("stairs A: arrive", up["top_xy"]), ("stairs B: leave", down["top_xy"])]}
meta = dict(theta_deg=math.degrees(theta), lower_median=lower_med, upper_median=upper_med, stairs=stairs_info,
            lens=lens, traj_total=float(step3d.sum()), G_lower=lower_med, G_upper=upper_med)
summary = {}
for name, want in (("lower", 0), ("upper", 2)):
    ids = idx[cls == want]
    traj = lid[ids]
    zf = floor_h[ids]
    xy0 = lid_s[ids, :2]
    x0, y0 = math.floor(xy0[:, 0].min() - 14), math.floor(xy0[:, 1].min() - 14)
    x1, y1 = math.ceil(xy0[:, 0].max() + 14), math.ceil(xy0[:, 1].max() + 14)
    nx, ny = int((x1 - x0) / RES), int((y1 - y0) / RES)
    grid = pl.Grid(RES, (x0, y0), (ny, nx))
    near = (pts[:, 0] > x0) & (pts[:, 0] < x1) & (pts[:, 1] > y0) & (pts[:, 1] < y1)
    pp = pts[near]
    d, j = cKDTree(xy0).query(pp[:, :2])
    hrel = pp[:, 2] - zf[j]                    # height above the floor the robot stood on nearby
    ok = d < 10.0
    pp, hrel = pp[ok], hrel[ok]

    def cell_counts(mask):
        q = pp[mask]
        r = ((q[:, 1] - y0) / RES).astype(int); cc = ((q[:, 0] - x0) / RES).astype(int)
        good = (r >= 0) & (r < ny) & (cc >= 0) & (cc < nx)
        cnt = np.zeros((ny, nx), np.int32)
        np.add.at(cnt, (r[good], cc[good]), 1)
        return cnt

    dd = d[ok]
    occ_cnt = cell_counts((hrel > 0.10) & (hrel < 1.20) & (dd < 7.0))      # obstacles: only reasonably close returns
    gnd_cnt = cell_counts(np.abs(hrel) <= 0.08)
    occ = occ_cnt >= 3
    lab, n = ndi.label(occ, structure=np.ones((3, 3)))
    sizes = ndi.sum(occ, lab, range(1, n + 1))
    occ = np.isin(lab, 1 + np.flatnonzero(sizes >= 6))               # drop specks (< 0.3 m)
    ground = ndi.binary_closing(gnd_cnt >= 1, structure=np.ones((3, 3)), iterations=2)
    swept = np.zeros((ny, nx), bool)                                  # rays from the robot's own poses
    last = None
    for p in xy0:
        if last is None or np.hypot(*(p - last)) > 0.3:
            pl.visible_from(occ, grid.w2g(*p), 6.0, RES, swept)
            last = p
    free = (ground | swept) & ~occ
    path_mask = np.zeros((ny, nx), bool)
    for r, cc in [grid.w2g(*p) for p in xy0]:
        path_mask[r, cc] = True
    corridor = ndi.binary_dilation(path_mask, structure=np.ones((3, 3)), iterations=8)   # the robot's own path is free (0.4 m: body + margin)
    occ &= ~corridor
    free |= corridor
    free = pl.keep_component(free, grid.w2g(*xy0[0])) & ~occ

    base_xy = lid[0, :2] if name == "lower" else np.array(up["top_xy"])
    area = free.sum() * RES ** 2
    print(f"[{name}] free area {area:.0f} m2 (README ~{431 if name == 'lower' else 336}) ; occupied cells {occ.sum()}")
    summary[name] = dict(area=float(area), traj_len=lens[name])

    # ---- Nav2 PGM + YAML --------------------------------------------------------------------------------
    img = np.full((ny, nx), 205, np.uint8); img[free] = 254; img[occ] = 0
    rr, cc_ = np.nonzero(free | occ)
    r0, r1, c0, c1 = max(rr.min() - 20, 0), min(rr.max() + 21, ny), max(cc_.min() - 20, 0), min(cc_.max() + 21, nx)
    org = (x0 + c0 * RES, y0 + r0 * RES)
    with open(FLOORS / f"floor_{name}.pgm", "wb") as f:
        h, w = img[r0:r1, c0:c1].shape
        f.write(f"P5\n{w} {h}\n255\n".encode()); f.write(np.flipud(img[r0:r1, c0:c1]).tobytes())
    open(FLOORS / f"floor_{name}.yaml", "w").write(
        f"image: floor_{name}.pgm\nmode: trinary\nresolution: {RES}\norigin: [{org[0]:.3f}, {org[1]:.3f}, 0.0]\n"
        f"negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")

    # ---- planning grid 0.10 m ----------------------------------------------------------------------------
    occ2 = block_any(occ[r0:r1, c0:c1], 2)
    free2 = (block_sum(free[r0:r1, c0:c1], 2) >= 2) & ~occ2
    free2 = pl.keep_component(free2, (int((xy0[0, 1] - org[1]) / 0.1), int((xy0[0, 0] - org[0]) / 0.1)))
    area_plan = free2.sum() * 0.01
    summary[name]["area_plan"] = float(area_plan)
    print(f"[{name}] free area on the 0.10 m planning grid: {area_plan:.0f} m2")
    np.savez_compressed(OUT / f"floor_{name}_plan.npz", free=free2, occ=occ2, res=0.1, origin=np.array(org),
                        base_xy=np.array(base_xy), stairs_a=np.array(marks[name][0][1]), stairs_b=np.array(marks[name][1][1]),
                        human_xy=xy0, human_z=zf, human_idx=ids)

    # ---- PNG ------------------------------------------------------------------------------------------------
    fig, ax = viz.new_fig(f"Floor plan - {name} floor (from real Go2 LiDAR, KISS-ICP map)")
    fig.subplots_adjust(left=0.06, right=0.985, top=0.92, bottom=0.07)
    rgb = np.full((r1 - r0, c1 - c0, 3), 0.93)
    rgb[free[r0:r1, c0:c1]] = (0.80, 0.90, 1.0); rgb[occ[r0:r1, c0:c1]] = (0.05, 0.05, 0.05)
    ext = (org[0], org[0] + (c1 - c0) * RES, org[1], org[1] + (r1 - r0) * RES)
    ax.imshow(rgb, origin="lower", extent=ext, interpolation="nearest")
    ax.plot(xy0[:, 0], xy0[:, 1], ".", color="tab:blue", ms=1.5, label=f"human-driven path ({lens[name]:.1f} m)")
    ax.plot(*base_xy, "*", color="gold", ms=26, mec="k", label="base (recording start)" if name == "lower" else "start of this floor")
    for (lab_, xy), mk, col in zip(marks[name], ["^", "v"], ["limegreen", "orange"]):
        ax.plot(*xy, mk, color=col, ms=18, mec="k", label=lab_)
    ax.set_aspect("equal"); ax.set_xlabel("x [m] (building-aligned)"); ax.set_ylabel("y [m]")
    ax.legend(loc="best", fontsize=14, framealpha=0.95)
    ax.text(0.01, 0.01, f"free floor {area_plan:.0f} m$^2$ (0.10 m planning grid, the number used everywhere)\n"
            f"map file resolution {RES} m ({area:.0f} m$^2$ counted on the 0.05 m grid, before planning-grid clean-up)",
            transform=ax.transAxes, fontsize=13, bbox=dict(fc="white", ec="gray"))
    viz.save(fig, FIG / f"floorplan_{name}.png")
    plt.imsave(FLOORS / f"floor_{name}.png", np.flipud(rgb))

meta["summary"] = summary
json.dump(meta, open(OUT / "floor_meta.json", "w"), indent=1)
np.savez(OUT / "traj_aligned.npz", lid=lid, floor_h=floor_h, cls=cls, Rm=Rm, lower=cls == 0, upper=cls == 2, stairs=cls == 1)
