"""Fixed-length SAC observation with optional route-controller inputs.

This module never requires XY coordinates, global heading, a map or SLAM.
Do not put simulator ground-truth pose into the policy observation.
Controller outputs may be computed externally from sensors/odometry.
"""
import numpy as np

LIDAR_BINS = 36
MAX_LIDAR_M = 10.0
MAX_SPEED_MPS = 5.0
MAX_STEER_RAD = float(np.deg2rad(24.0))
OBS_SIZE = LIDAR_BINS + 1 + 1 + 2 + 2 + 2 + 1  # 45


def make_observation(scan, measured_speed, last_steer,
                     wall_cmd, gap_cmd, pure_pursuit_cmd=None,
                     localized=False):
    """Return float32 observation vector (45,); commands are (steer, speed).

    The final element is 0 without localization+path, 1 with a valid PP command.
    We intentionally keep PP slots present but zero when unavailable.
    """
    readings = np.asarray(scan, dtype=np.float64).reshape(-1)
    if readings.size < LIDAR_BINS:
        raise ValueError(f"Expected >={LIDAR_BINS} lidar rays")
    readings = np.nan_to_num(readings, nan=0.0, posinf=MAX_LIDAR_M, neginf=0.0)
    readings = np.clip(readings, 0.0, MAX_LIDAR_M)
    # Minimum distance in each angular bin preserves nearby hazards.
    edges = np.linspace(0, readings.size, LIDAR_BINS + 1, dtype=int)
    pooled = np.array([np.min(readings[edges[i]:edges[i + 1]])
                       for i in range(LIDAR_BINS)], dtype=np.float32)

    def normalize_cmd(command):
        steer, speed = map(float, command)
        return [float(np.clip(steer / MAX_STEER_RAD, -1., 1.)),
                float(np.clip(speed / MAX_SPEED_MPS, 0., 1.))]

    available = bool(localized and pure_pursuit_cmd is not None)
    pp = normalize_cmd(pure_pursuit_cmd) if available else [0.0, 0.0]
    vec = np.asarray(
        list(pooled / MAX_LIDAR_M)
        + [float(np.clip(measured_speed / MAX_SPEED_MPS, -1., 1.)),
           float(np.clip(last_steer / MAX_STEER_RAD, -1., 1.))]
        + normalize_cmd(wall_cmd)
        + normalize_cmd(gap_cmd)
        + pp
        + [float(available)],
        dtype=np.float32,
    )
    assert vec.shape == (OBS_SIZE,)
    return vec
