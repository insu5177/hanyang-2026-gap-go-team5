"""ROS2-independent port of the user's ReactiveFollowGap controller.

Maintains original gap scoring, safety bubbles, arc checking, speed smoothing.
No localization/SLAM required. For a new episode, construct a new instance
or call reset().
"""
import numpy as np


class GapController:
    def __init__(self):
        self.max_steer = np.deg2rad(24.0)
        self.wheelbase = 0.3302
        self.lidar_offset = 0.275
        self.car_front = 0.54
        self.car_rear = 0.19
        self.car_half_width = 0.19
        self.lookahead = 2.8
        self.bubble_radius = 0.18
        self.bubble_distance = 3.2
        self.max_range = 8.0
        self.max_speed = 3.0
        self.max_speed_rise_per_scan = 0.14
        self.emergency_clearance = 0.15
        self.no_gap_stop_distance = 0.6
        self.recover_steering = False
        self.steer_candidates = np.deg2rad(np.linspace(-24, 24, 25))
        self.s_samples = np.linspace(0.0, self.lookahead, 36)
        self.reset()

    def reset(self):
        self.prev_speed = 0.0
        self.prev_steer = 0.0
        self.prev_gap_angle = 0.0
        self.dodge_sign = 0.0
        self.dodge_lock_scans = 0
        self.scan_count = 0
        self.last_gap_angle = 0.0
        self.last_gap_exists = False
        self.last_clearance = 0.0

    def choose_gap_angle(self, ranges, angles, angle_increment):
        fov = np.abs(angles) <= np.deg2rad(75.0)
        valid_fov = (ranges > 0.05) & fov
        # Adaptive bubble distance: never wipe out the open corridor ahead when far wall is < bubble_distance!
        max_fov = float(np.percentile(ranges[valid_fov], 95)) if np.any(valid_fov) else self.bubble_distance
        eff_dist = min(1.85, max(0.75, 0.78 * max_fov))
        free = valid_fov.copy()
        close = np.flatnonzero(valid_fov & (ranges < eff_dist))
        for i in close:
            expansion = int(np.ceil(np.arctan2(self.bubble_radius, ranges[i]) / angle_increment))
            start = max(0, i - expansion)
            end = min(len(free), i + expansion + 1)
            free[start:end] = False
        padded = np.r_[False, free, False].astype(np.int8)
        edges = np.diff(padded)
        starts = np.flatnonzero(edges == 1)
        ends = np.flatnonzero(edges == -1)
        if len(starts) == 0:
            return 0.0, False
        front_mask = np.abs(angles) <= 0.25
        front_obs_close = bool(np.any(front_mask) and float(np.min(ranges[front_mask])) < 1.35)
        scores = []
        centers = []
        for a, b in zip(starts, ends):
            # Depth-weighted target inside the gap (avoids aiming halfway into the approaching wall!)
            seg_r = ranges[a:b]
            seg_a = angles[a:b]
            w = np.power(np.maximum(seg_r, 0.1), 1.5)
            center_angle = float(np.sum(seg_a * w) / np.sum(w))
            width = (b - a) * angle_increment
            depth = float(np.median(ranges[a:b]))
            # Moderate opposite-sign hysteresis (stops left<->right hunting on obstacle, still allows zigzag flips)
            if abs(self.prev_gap_angle) < 0.06:
                hyst_w = 0.05
            elif center_angle * self.prev_gap_angle < 0.0:
                hyst_w = 1.40 if front_obs_close else 0.45
            else:
                hyst_w = 0.06
            # Strongly prefer wider passages over narrow wall slivers (prevents COLLISION_GUARD traps & left/right flips)
            score = (2.2 * width + 0.030 * depth - 0.03 * abs(center_angle)
                     - hyst_w * abs(center_angle - self.prev_gap_angle))
            scores.append(score)
            centers.append(center_angle)
        best = int(np.argmax(scores))
        goal_angle = float(centers[best])

        self.prev_gap_angle = goal_angle
        return goal_angle, True

    def evaluate_arcs(self, obs_x, obs_y, gap_angle):
        steer = self.steer_candidates
        s = self.s_samples
        curvature = np.tan(steer) / self.wheelbase
        heading = curvature[:, None] * s[None, :]
        path_x = np.broadcast_to(s[None, :], heading.shape).copy()
        path_y = np.zeros_like(path_x)
        nonzero = np.abs(curvature) > 1e-5
        path_x[nonzero] = np.sin(heading[nonzero]) / curvature[nonzero, None]
        path_y[nonzero] = (1.0 - np.cos(heading[nonzero])) / curvature[nonzero, None]

        if obs_x.size:
            dx = obs_x[None, None, :] - path_x[:, :, None]
            dy = obs_y[None, None, :] - path_y[:, :, None]
            c = np.cos(heading)[:, :, None]
            sn = np.sin(heading)[:, :, None]
            longitudinal = dx * c + dy * sn
            lateral = -dx * sn + dy * c
            collision = ((longitudinal >= -0.05)
                         & (longitudinal <= self.car_front)
                         & (np.abs(lateral) <= self.car_half_width+0.045))
            hit = np.any(collision, axis=2)
            first_index = np.where(hit.any(axis=1), hit.argmax(axis=1), len(s) - 1)
            clearance = s[first_index]
            # Predictive lateral-margin cost over the next 1.25m of each arc (keeps smooth wall clearance & centers in zigzags)
            near_s = s <= 1.25
            in_band = ((longitudinal[:, near_s, :] >= -0.05)
                       & (longitudinal[:, near_s, :] <= self.car_front))
            abs_lat = np.where(in_band, np.abs(lateral[:, near_s, :]), 1.0)
            min_lat = np.min(abs_lat, axis=(1, 2))
            lat_margin_cost = np.maximum(0.0, 0.36 - min_lat)
        else:
            clearance = np.full(steer.shape, self.lookahead)
            lat_margin_cost = np.zeros_like(steer)

        aim_index = int(np.argmin(np.abs(s - 1.0)))
        bearing = np.arctan2(path_y[:, aim_index], path_x[:, aim_index])
        bearing_error = np.abs(np.arctan2(np.sin(bearing - gap_angle), np.cos(bearing - gap_angle)))
        max_clearance = float(np.max(clearance))
        clearance_limit = max(0.70, max_clearance - 0.25)
        safe_mask = clearance >= clearance_limit
        if not np.any(safe_mask):
            safe_mask = clearance == max_clearance
        same_side = (steer * self.prev_steer) >= 0.0
        same_side_clr = float(np.max(clearance[same_side])) if np.any(same_side) else 0.0
        opp_flip = ((steer * self.prev_steer) < 0.0) & (abs(self.prev_steer) >= 0.10) & (same_side_clr >= 0.95)
        flip_pen = np.where(opp_flip, 0.25, 0.0)
        scores = (1.8 * (clearance / self.lookahead)
                  - 1.4 * bearing_error
                  - 2.2 * lat_margin_cost
                  - 0.10 * (np.abs(steer) / self.max_steer)
                  - 0.12 * (np.abs(steer - self.prev_steer) / self.max_steer)
                  - flip_pen)
        scores[~safe_mask] = -np.inf
        best = int(np.argmax(scores))
        return float(steer[best]), clearance

    def get_speed(self, safe_distance, steering):
        if safe_distance < self.emergency_clearance:
            return 0.3
        speed_by_distance = float(np.interp(
            safe_distance, [0.45, 0.90, 1.40, 1.95, 2.55],
            [1.00, 1.40, 1.95, 2.75, 3.50]))
        angle_deg = abs(float(np.rad2deg(steering)))
        speed_by_steer = float(np.interp(
            angle_deg, [0.0, 7.0, 15.0, 24.0],
            [3.50, 2.75, 1.90, 1.45]))
        return max(0.0, min(self.max_speed, speed_by_distance, speed_by_steer))

    def step(self, ranges, angle_min, angle_increment, range_min=0.01, range_max=30.0):
        """Return (steering_rad, target_speed_mps) for one LiDAR scan.

        angle_min and angle_increment are in radians; ranges in meters.
        Call this once per incoming scan, not once per physics substep if
        you later decouple sensor and physics frequencies.
        """
        if len(ranges) == 0 or angle_increment <= 0.0:
            self.prev_speed = 0.0
            return 0.0, 0.0
        full_ranges = np.asarray(ranges, dtype=float)
        all_angles = angle_min + np.arange(len(full_ranges)) * angle_increment
        in_front = np.abs(all_angles) <= np.deg2rad(90.0)
        raw = full_ranges[in_front]
        angles = all_angles[in_front]
        if raw.size == 0:
            self.prev_speed = 0.0
            return 0.0, 0.0
        min_valid = max(float(range_min), 0.05)
        gap_ranges = np.where(np.isposinf(raw), self.max_range, raw)
        gap_ranges = np.nan_to_num(gap_ranges, nan=0.0, neginf=0.0, posinf=self.max_range)
        gap_ranges = np.where(gap_ranges >= min_valid, gap_ranges, 0.0)
        gap_ranges = np.minimum(gap_ranges, self.max_range)
        if not np.any(gap_ranges > 0.0):
            self.prev_speed = 0.0
            return 0.0, 0.0

        gap_goal, gap_exists = self.choose_gap_angle(gap_ranges, angles, angle_increment)
        valid = (np.isfinite(raw) & (raw >= min_valid) & (raw < self.lookahead + 1.0))
        measured = raw[valid]
        obstacle_angles = angles[valid]
        obs_x = (measured * np.cos(obstacle_angles) + self.lidar_offset)[::2]
        obs_y = (measured * np.sin(obstacle_angles))[::2]
        steering, clearance_options = self.evaluate_arcs(obs_x, obs_y, gap_goal)
        steering = float(np.clip(steering, self.prev_steer - 0.30, self.prev_steer + 0.30))
        steering = float(np.clip(steering, -self.max_steer, self.max_steer))
        actual_idx = int(np.argmin(np.abs(self.steer_candidates - steering)))
        clearance = float(clearance_options[actual_idx])
        front_cone = (np.abs(angles) <= np.deg2rad(18.0)) & (gap_ranges > 0.05)
        front_dist = float(np.percentile(gap_ranges[front_cone], 10)) if np.any(front_cone) else self.lookahead
        eff_dist_spd = min(clearance, front_dist + 0.10)
        if not gap_exists and clearance < self.no_gap_stop_distance:
            speed = 0.85
        else:
            speed = self.get_speed(eff_dist_spd, steering)
        if self.recover_steering and speed == 0.0:
            # The guarded drive selector still validates the full braking sweep at measured speed.
            reachable = np.abs(self.steer_candidates - self.prev_steer) <= 0.12
            alternatives = np.flatnonzero(reachable & (clearance_options >= self.emergency_clearance))
            if alternatives.size:
                headings = self.steer_candidates[alternatives]
                # Keep steering changes small and prefer more clearance for equal changes.
                order = np.lexsort((-clearance_options[alternatives], np.abs(headings - self.prev_steer)))
                best = alternatives[order[0]]
                steering, clearance = float(self.steer_candidates[best]), float(clearance_options[best])
                speed = min(self.get_speed(clearance, steering), self.get_speed(self.emergency_clearance, steering))
        if speed > self.prev_speed:
            speed = min(speed, self.prev_speed + self.max_speed_rise_per_scan)
        self.prev_speed = float(speed)
        self.prev_steer = steering
        self.scan_count += 1
        self.last_gap_angle = gap_goal
        self.last_gap_exists = gap_exists
        self.last_clearance = clearance
        return steering, float(speed)
