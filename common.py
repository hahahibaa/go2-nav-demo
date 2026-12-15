"""Shared paths, bag access and small helpers."""
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

HERE = Path(__file__).resolve().parent
DATA = Path(os.environ.get("CIVIL_DATA", Path.home() / "data" / "civil"))
BAG = DATA / "bag"
OUT = HERE / "out"
OUT.mkdir(exist_ok=True)
FIG = OUT / "figs"
FIG.mkdir(exist_ok=True)

# ---- facts from the dataset README -------------------------------------------------
LIDAR_CLOCK_OFFSET = 200_466_297.522          # s, add to point timestamps -> robot clock
BASE_TO_LIDAR_XYZ = (0.171, 0.0, 0.0908)
BASE_TO_LIDAR_RPY_DEG = (0.784, -0.533, 90.95)
LIDAR_HEIGHT_ABOVE_FLOOR = 0.47               # m
FLOOR_Z_IN_BASE = 0.0908 - LIDAR_HEIGHT_ABOVE_FLOOR      # floor level relative to base_link z (m), = -0.379
MIN_RANGE = 0.5                               # m, drop returns on the robot's own body


def T_base_lidar():
    T = np.eye(4)
    T[:3, :3] = R.from_euler("xyz", BASE_TO_LIDAR_RPY_DEG, degrees=True).as_matrix()
    T[:3, 3] = BASE_TO_LIDAR_XYZ
    return T


def open_bag():
    from rosbags.highlevel import AnyReader
    return AnyReader([BAG])


def cloud_arrays(msg):
    """PointCloud2 -> dict of 1-D numpy arrays (x, y, z, intensity, ring, timestamp)."""
    kinds = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
    names, fmts, offs = [], [], []
    for f in msg.fields:
        names.append(f.name); fmts.append(kinds[f.datatype]); offs.append(f.offset)
    dt = np.dtype({"names": names, "formats": fmts, "offsets": offs, "itemsize": msg.point_step})
    n = msg.width * msg.height
    arr = np.frombuffer(np.asarray(msg.data, np.uint8).tobytes(), dtype=dt, count=n)
    return {k: arr[k] for k in names}


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def voxel_unique(points, voxel):
    """cheap voxel down-sampling: keep one point per voxel (first hit)."""
    key = np.floor(points / voxel).astype(np.int64)
    key -= key.min(0)
    dims = key.max(0) + 1
    flat = (key[:, 0] * dims[1] + key[:, 1]) * dims[2] + key[:, 2]
    _, idx = np.unique(flat, return_index=True)
    return points[idx]
