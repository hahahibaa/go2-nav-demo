"""KISS-ICP with a gravity (planar-rotation) constraint.

The scans are already levelled with the IMU, so the true roll/pitch of the sensor in that frame is ~0.
Plain KISS-ICP is free to tilt, and with a 16-beam LiDAR whose points are dominated by the floor it slowly
'climbs' an imaginary ramp (we measured several metres of vertical drift in 300 s). Here the estimated
rotation is projected to a pure yaw rotation before the pose is used to update the local map.
"""
import numpy as np
from kiss_icp.kiss_icp import KissICP


def yaw_only(T):
    yaw = np.arctan2(T[1, 0], T[0, 0])
    out = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    out[:2, :2] = [[c, -s], [s, c]]
    out[:3, 3] = T[:3, 3]
    return out


class PlanarKissICP(KissICP):
    def register_frame(self, frame, timestamps):
        frame = self.preprocessor.preprocess(frame, timestamps, self.last_delta)
        source, frame_downsample = self.voxelize(frame)
        sigma = self.adaptive_threshold.get_threshold()
        initial_guess = self.last_pose @ self.last_delta
        new_pose = self.registration.align_points_to_map(
            points=source, voxel_map=self.local_map, initial_guess=initial_guess,
            max_correspondance_distance=3 * sigma, kernel=sigma)
        new_pose = yaw_only(new_pose)                                   # gravity constraint
        model_deviation = np.linalg.inv(initial_guess) @ new_pose
        self.adaptive_threshold.update_model_deviation(model_deviation)
        self.local_map.update(frame_downsample, new_pose)
        self.last_delta = np.linalg.inv(self.last_pose) @ new_pose
        self.last_pose = new_pose
        return frame, source
