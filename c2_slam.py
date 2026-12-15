"""C2: LiDAR-only SLAM (KISS-ICP) on /lidar_points -> poses, global map, leg-odometry comparison.

Outputs (out/): poses.npz, civil_map.ply, odom.npz
Frame: "map" = base_link at the first scan, z shifted so the starting floor is z = 0 (gravity aligned
via the calibrated base->lidar rotation, roll/pitch < 1 deg).
"""
import sys
import time

import numpy as np
import open3d as o3d
from kiss_icp.config import load_config
from planar_kiss import PlanarKissICP as KissICP     # KISS-ICP + gravity (yaw-only) constraint, see planar_kiss.py

from scipy.spatial.transform import Rotation as Rot
from common import (OUT, open_bag, cloud_arrays, stamp_s, T_base_lidar, MIN_RANGE, LIDAR_HEIGHT_ABOVE_FLOOR,
                    voxel_unique)

DESKEW = "--deskew" in sys.argv
MAP_VOXEL = 0.05
MAX_RANGE = 30.0          # indoor: ignore far returns
KISS_VOXEL = 0.2

cfg = load_config(None)
cfg.data.max_range = MAX_RANGE
cfg.data.min_range = MIN_RANGE
cfg.data.deskew = DESKEW
cfg.mapping.voxel_size = KISS_VOXEL
odom = KissICP(cfg)
T_bl = T_base_lidar()
T_bl_inv = np.linalg.inv(T_bl)
print("deskew:", DESKEW)

# ---- IMU orientation: the Go2 body pitches/rolls up to +-25 deg (gait, stairs), so every scan is
# ---- levelled with the IMU roll/pitch before SLAM (yaw is left to the LiDAR registration).
imu_t, imu_q = [], []
with open_bag() as rd:
    ic = [c for c in rd.connections if c.topic == "/imu/data"][0]
    for c, t, raw in rd.messages(connections=[ic]):
        m = rd.deserialize(raw, c.msgtype)
        imu_t.append(stamp_s(m.header)); o = m.orientation; imu_q.append([o.x, o.y, o.z, o.w])
imu_t, imu_q = np.array(imu_t), np.array(imu_q)
R_BL = Rot.from_matrix(T_bl[:3, :3])        # imu_link assumed identical to base_link (README)
print("imu samples", len(imu_t))


def level_rotation(t):
    k = min(np.searchsorted(imu_t, t), len(imu_t) - 1)
    R_wl = Rot.from_quat(imu_q[k]) * R_BL           # lidar orientation in the world
    yaw, pitch, roll = R_wl.as_euler("ZYX")
    return Rot.from_euler("ZYX", [0.0, pitch, roll])   # applied to lidar points -> gravity-aligned, lidar-yaw frame


poses, stamps, chunks, bag_t = [], [], [], []
merged = np.zeros((0, 3), np.float32)
t0 = time.time()
with open_bag() as rd:
    lid = [c for c in rd.connections if c.topic == "/lidar_points"][0]
    n = lid.msgcount
    for i, (c, t, raw) in enumerate(rd.messages(connections=[lid])):
        msg = rd.deserialize(raw, c.msgtype)
        a = cloud_arrays(msg)
        xyz = np.c_[a["x"], a["y"], a["z"]].astype(np.float64)
        ts = a["timestamp"]
        ok = np.isfinite(xyz).all(1) & np.isfinite(ts)
        xyz, ts = xyz[ok], ts[ok]
        r = np.linalg.norm(xyz, axis=1)
        keep = (r > MIN_RANGE) & (r < MAX_RANGE)
        xyz, ts = xyz[keep], ts[keep]
        tn = (ts - ts.min()) / max(ts.max() - ts.min(), 1e-6)       # normalised per-point time
        xyz = level_rotation(stamp_s(msg.header) + 0.05).apply(xyz)   # gravity-align the scan
        frame, _ = odom.register_frame(xyz, tn)
        pose = odom.last_pose.copy()
        poses.append(pose); stamps.append(stamp_s(msg.header))
        # map points: per-scan voxel, then transform into the map frame
        # (map = gravity-aligned lidar frame at t0; z shifted so the start floor is z = 0)
        f = voxel_unique(np.asarray(frame), MAP_VOXEL)
        pm = f @ pose[:3, :3].T + pose[:3, 3]
        pm[:, 2] += LIDAR_HEIGHT_ABOVE_FLOOR
        chunks.append(pm.astype(np.float32))
        if len(chunks) >= 150:
            merged = voxel_unique(np.vstack([merged] + chunks), MAP_VOXEL).astype(np.float32)
            chunks = []
        if i % 300 == 0:
            print(f"  scan {i}/{n}  t={time.time() - t0:.0f}s  pos={pose[:3, 3].round(2)}  map pts={len(merged)}", flush=True)
merged = voxel_unique(np.vstack([merged] + chunks), MAP_VOXEL).astype(np.float32)
poses = np.array(poses)
np.savez(OUT / ("poses_deskew.npz" if DESKEW else "poses.npz"), poses=poses, stamps=np.array(stamps))
pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(merged.astype(np.float64)))
o3d.io.write_point_cloud(str(OUT / ("civil_map_deskew.ply" if DESKEW else "civil_map.ply")), pcd)
print(f"saved {len(poses)} poses, {len(merged)} map points in {time.time() - t0:.0f}s")

# ---- leg odometry --------------------------------------------------------------------
if not DESKEW:
    ot, op, oq = [], [], []
    with open_bag() as rd:
        oc = [c for c in rd.connections if c.topic == "/odom"][0]
        for c, t, raw in rd.messages(connections=[oc]):
            m = rd.deserialize(raw, c.msgtype)
            P, Q = m.pose.pose.position, m.pose.pose.orientation
            ot.append(stamp_s(m.header)); op.append([P.x, P.y, P.z]); oq.append([Q.x, Q.y, Q.z, Q.w])
    np.savez(OUT / "odom.npz", t=np.array(ot), p=np.array(op), q=np.array(oq))
    print("odom msgs:", len(ot))
