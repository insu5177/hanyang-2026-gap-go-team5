"""Portable, unmodified V11b path-risk calculation from provided source.

The _predict_steer and _risk method bodies below are AST-equivalent to the
uploaded environments/v11b_path_risk_wrapper.py. Only initialization and
external sensor adapter are new. No Gym or ROS imports required here.
"""
import math
from types import SimpleNamespace
import numpy as np

LIDAR_ANGLE_MIN = -2.35
LIDAR_ANGLE_SPAN = 4.70
MAX_STEER = math.radians(24.0)

class RiskAdapter:
    def __init__(self, geometry):
        self.wheelbase = float(geometry["lf"]) + float(geometry["lr"])
        self.half_length = float(geometry["length"]) / 2 + 0.04
        self.half_width = float(geometry["width"]) / 2 + 0.06
        self.reaction_time = 0.15
        self.brake_decel = 2.5
        self.safety_margin = 0.30
        self.max_horizon = 20.0
        self.path_sample_step = 0.15
        self.env = SimpleNamespace(unwrapped=SimpleNamespace(
            controller_wall=(0.0, 0.0), sim_obs={}))

    def update(self, scan, speed, wall_cmd):
        base = self.env.unwrapped
        base.controller_wall = wall_cmd
        base.sim_obs = {"scans": [np.asarray(scan, dtype=np.float64)],
                        "linear_vels_x": [float(speed)]}

    def _predict_steer(self, steer_action):
        base = self.env.unwrapped
        return float(np.clip(float(base.controller_wall[0]) + 0.1 * float(steer_action), -MAX_STEER, MAX_STEER))

    def _risk(self, steer_action=0.0):
        base = self.env.unwrapped
        speed = max(0.0, float(base.sim_obs['linear_vels_x'][0]))
        scan = np.asarray(base.sim_obs['scans'][0], dtype=np.float64).reshape(-1)
        if scan.size < 3:
            raise ValueError('Invalid LiDAR scan')
        valid = np.isfinite(scan) & (scan > 0.05)
        valid_count = int(valid.sum())
        stopping_distance = speed * self.reaction_time + speed ** 2 / (2.0 * self.brake_decel) + self.safety_margin
        horizon = min(self.max_horizon, max(3.0, stopping_distance + 1.0))
        steer = self._predict_steer(steer_action)
        first_hit = None
        front_nearest = float('inf')
        if valid_count:
            angles = np.linspace(float(LIDAR_ANGLE_MIN), float(LIDAR_ANGLE_MIN + LIDAR_ANGLE_SPAN), scan.size)
            center = scan.size // 2
            front = scan[max(0, center - 35):min(scan.size, center + 36)]
            front = front[np.isfinite(front) & (front > 0.05)]
            if front.size:
                front_nearest = float(front.min())
            px = scan[valid] * np.cos(angles[valid])
            py = scan[valid] * np.sin(angles[valid])
            keep = (px > -self.half_length) & (px < horizon + self.half_length) & (np.hypot(px, py) < horizon + self.half_length + self.half_width)
            px = px[keep]
            py = py[keep]
            if px.size:
                samples = np.linspace(0.0, horizon, max(2, int(math.ceil(horizon / self.path_sample_step)) + 1))
                curvature = math.tan(steer) / self.wheelbase
                if abs(curvature) < 1e-08:
                    cx = samples
                    cy = np.zeros_like(samples)
                    yaw = np.zeros_like(samples)
                else:
                    arc_s = np.minimum(samples, 0.7 / abs(curvature))
                    yaw = curvature * arc_s
                    tail = samples - arc_s
                    cx = np.sin(yaw) / curvature + tail * np.cos(yaw)
                    cy = (1.0 - np.cos(yaw)) / curvature + tail * np.sin(yaw)
                dx = px[:, None] - cx[None, :]
                dy = py[:, None] - cy[None, :]
                local_x = np.cos(yaw)[None, :] * dx + np.sin(yaw)[None, :] * dy
                local_y = -np.sin(yaw)[None, :] * dx + np.cos(yaw)[None, :] * dy
                occupied = (np.abs(local_x) <= self.half_length) & (np.abs(local_y) <= self.half_width)
                on_path = occupied.any(axis=0)
                if on_path.any():
                    first_hit = float(samples[np.flatnonzero(on_path)[0]])
        no_scan = valid_count == 0
        path_hit = first_hit is not None
        clearance = first_hit if path_hit else horizon
        margin = clearance - stopping_distance
        ttc = clearance / max(speed, 0.05)
        visibility_limited = stopping_distance > horizon
        shield = no_scan or (path_hit and margin < 0.0) or visibility_limited
        if no_scan:
            reason = 'lidar_invalid'
        elif path_hit and margin < 0.0:
            reason = 'predicted_path'
        elif visibility_limited:
            reason = 'visibility_limit'
        else:
            reason = 'none'
        return {'speed': speed, 'stop': stopping_distance, 'horizon': horizon, 'path_hit': path_hit, 'clearance': clearance, 'margin': margin, 'ttc': ttc, 'steer': steer, 'shield': shield, 'reason': reason, 'scan_count': valid_count, 'front_nearest': front_nearest, 'visibility_limited': visibility_limited}
