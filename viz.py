"""Plot helpers shared by the figure scripts (1920x1080, titled, readable)."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({"font.size": 15, "axes.titlesize": 22, "axes.labelsize": 16, "figure.dpi": 100,
                     "savefig.dpi": 100, "axes.grid": False})
W, H = 19.2, 10.8


def new_fig(title, nax=1, w=W, h=H, vertical=False, **kw):
    fig, axs = plt.subplots(nax, 1, figsize=(w, h), **kw) if vertical else plt.subplots(1, nax, figsize=(w, h), **kw)
    fig.suptitle(title, fontsize=26, fontweight="bold", y=0.975)
    return fig, axs


def world_rgb(grid, truth_free=None, K=None, free_known_col=(0.78, 0.90, 1.0)):
    """RGB image: true world faded (if given), learned map on top (K: -1 unknown, 0 free, 1 occ)."""
    img = np.ones(grid.shape + (3,))
    if truth_free is not None:
        img[~truth_free] = (0.82, 0.82, 0.82)
    if K is not None:
        img[K == 0] = free_known_col
        img[K == 1] = (0.05, 0.05, 0.05)
    return img


def show(ax, img, grid, **kw):
    ax.imshow(img, origin="lower", extent=grid.extent(), interpolation="nearest", **kw)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")


def save(fig, path):
    fig.savefig(path)
    plt.close(fig)
    print("saved", path)
