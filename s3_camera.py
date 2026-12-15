"""S3: 'what the robot saw' - six colour frames spread along the walk, located on the floor plans."""
import json

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import planlib as pl
import viz
from common import OUT, FIG, open_bag, stamp_s

TOPIC = "/camera/color/image_raw/compressed"
P = np.load(OUT / "poses.npz")
st = P["stamps"]
T = np.load(OUT / "traj_aligned.npz")
lid, lower, upper = T["lid"], T["lower"], T["upper"]


def pick(mask, fracs):
    idx = np.flatnonzero(mask)
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(lid[idx, :2], axis=0), axis=1))]
    return [int(idx[np.searchsorted(d, f * d[-1])]) for f in fracs]


pose_ids = pick(lower, [0.08, 0.40, 0.75]) + pick(upper, [0.15, 0.50, 0.85])
targets = st[pose_ids]
best = [(1e9, None, None)] * len(targets)
with open_bag() as rd:
    cc = [c for c in rd.connections if c.topic == TOPIC][0]
    for c, t, raw in rd.messages(connections=[cc]):
        msg = rd.deserialize(raw, c.msgtype)
        s = stamp_s(msg.header)
        for k, tg in enumerate(targets):
            if abs(s - tg) < best[k][0]:
                best[k] = (abs(s - tg), s, np.asarray(msg.data, np.uint8).tobytes())
imgs = [cv2.cvtColor(cv2.imdecode(np.frombuffer(b[2], np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB) for b in best]
print("frame/pose time offsets [s]:", [round(b[0], 3) for b in best])
for k, im in enumerate(imgs):
    cv2.imwrite(str(OUT / f"snapshot_{k + 1}.jpg"), cv2.cvtColor(im, cv2.COLOR_RGB2BGR))

fig = plt.figure(figsize=(19.2, 10.8))
fig.suptitle("What the robot saw: colour snapshots along the walk, located on the floor plans", fontsize=26, fontweight="bold", y=0.975)
gs = fig.add_gridspec(2, 2, left=0.03, right=0.98, top=0.92, bottom=0.04, wspace=0.05, hspace=0.12,
                      width_ratios=[1.05, 1.0])
inner = gs[:, 1].subgridspec(3, 2, hspace=0.18, wspace=0.04)
for r, name in enumerate(("lower", "upper")):
    z = np.load(OUT / f"floor_{name}_plan.npz")
    grid = pl.Grid(float(z["res"]), tuple(z["origin"]), z["free"].shape)
    ax = fig.add_subplot(gs[r, 0])
    rgb = np.full(grid.shape + (3,), 0.95)
    rgb[z["free"]] = (0.80, 0.90, 1.0)
    rgb[z["occ"]] = (0.05, 0.05, 0.05)
    ax.imshow(rgb, origin="lower", extent=grid.extent(), interpolation="nearest")
    rr, cc_ = np.nonzero(z["free"])
    x0, y0 = grid.g2w(rr.min(), cc_.min()); x1, y1 = grid.g2w(rr.max(), cc_.max())
    ax.set_xlim(x0 - 1, x1 + 1); ax.set_ylim(y0 - 1, y1 + 1)
    hx = z["human_xy"]
    for sg in np.split(hx, np.flatnonzero(np.diff(z["human_idx"]) > 3) + 1):      # the floor is visited in separate runs
        ax.plot(sg[:, 0], sg[:, 1], "-", color="tab:blue", lw=1.2)
    for k, pid in enumerate(pose_ids):
        if (name == "lower") == (k < 3):
            x, y = lid[pid, :2]
            ax.plot(x, y, "o", color="crimson", ms=22, mec="k", zorder=5)
            ax.text(x, y, str(k + 1), color="w", ha="center", va="center", fontsize=13, fontweight="bold", zorder=6)
    ax.set_aspect("equal"); ax.set_title(f"{name} floor", fontsize=16); ax.set_xticks([]); ax.set_yticks([])
for k in range(6):
    ax = fig.add_subplot(inner[k // 2, k % 2])
    ax.imshow(imgs[k]); ax.axis("off")
    fl = "lower" if k < 3 else "upper"
    ax.set_title(f"{k + 1}  ({fl} floor, t = {best[k][1] - st[0]:.0f} s)", fontsize=14, fontweight="bold")
viz.save(fig, FIG / "camera_snapshots.png")
