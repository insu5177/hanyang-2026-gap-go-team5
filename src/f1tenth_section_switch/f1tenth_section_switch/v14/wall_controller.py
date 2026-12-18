"""Gym-compatible port of F1TENTH ROS2 WallFollow V7 logic.

Input: LiDAR ranges, scan geometry, yaw, simulation time.
Output: (steering_angle_rad, desired_speed_mps).
No ROS2 dependency. This is a port, not yet behaviorally validated against ROS2.
"""
import math
import numpy as np


class WallController:
    def __init__(self):
        self.kp, self.ki, self.kd = 0.8, 0.0, 0.005
        self.desired_distance = 0.8
        self.lookahead_distance = 1.0
        self.max_steering_angle = math.radians(24.0)
        self.integral_limit = 2.0
        self.derivative_limit = 5.0
        self.corner_front_distance = 2.5
        self.left_turn_steer = math.radians(24.0)
        self.left_turn_speed = 0.50
        self.turn_target_yaw = math.radians(60.0)
        self.turn_arc_max_seconds = 1.6
        self.turn_timeout = 2.0  # retained for parity with original configuration
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.error = 0.0
        self.prev_time = None
        self.angle_min = 0.0
        self.angle_max = 0.0
        self.angle_increment = 0.0
        self.range_min = 0.0
        self.range_max = 30.0
        self.front_distance = self.range_max
        self.side_opening = False
        self._last_side_opening = False
        self.passed_gap = False
        self.first_gap_seen_at = None
        self.left_turn_ready = False
        self.left_turn_count = 0
        self.turn_rearm_count = 0
        self.turn_cooldown_until = 0.0
        self.mode = 'NORMAL'
        self.yaw = None
        self.turn_yaw_start = None
        self.turn_started_at = None
        self.turn_recover_frames = 0
        self.turn_failed = False
        self.last_status_time = -100.0
        self.last_event = ''

    def _get_range(self, ranges, angle):
        if self.angle_increment <= 0.0 or len(ranges) == 0:
            return self.range_max
        if angle < self.angle_min or angle > self.angle_max:
            return self.range_max
        index = int(np.clip(round((angle - self.angle_min) / self.angle_increment), 0, len(ranges) - 1))
        measured = float(ranges[index])
        if not np.isfinite(measured) or measured <= self.range_min or measured >= self.range_max:
            near = np.asarray(ranges[max(0, index - 2): min(len(ranges), index + 3)], dtype=float)
            valid = near[np.isfinite(near) & (near > self.range_min) & (near < self.range_max)]
            measured = float(np.median(valid)) if valid.size else self.range_max
        return float(np.clip(measured, self.range_min, self.range_max))

    def _reset_pid(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = None

    def _get_error(self, ranges, dist, now):
        angle_a = math.radians(45.0)
        angle_b = math.radians(90.0)
        theta = angle_b - angle_a
        a = self._get_range(ranges, angle_a)
        b = self._get_range(ranges, angle_b)
        right_a = self._get_range(ranges, math.radians(-45.0))
        right_b = self._get_range(ranges, math.radians(-90.0))
        front = self._get_range(ranges, 0.0)
        left_open = (a > 2.0 and a > 1.5 * b) or b > 1.5
        right_open = (right_a > 2.0 and right_a > 1.5 * right_b) or right_b > 1.5
        self.side_opening = front > 3.0 and left_open and right_open
        if self.side_opening != self._last_side_opening:
            if self.side_opening and not self.passed_gap:
                self.passed_gap = True
                self.first_gap_seen_at = now
                self.left_turn_ready = True
            self._last_side_opening = self.side_opening
        if self.side_opening:
            self.integral = 0.0
            self.prev_error = 0.0
            return 0.0
        alpha = math.atan2(a * math.cos(theta) - b, a * math.sin(theta))
        current_distance = b * math.cos(alpha)
        future_distance = current_distance + self.lookahead_distance * math.sin(alpha)
        return float(future_distance - dist)

    def _pid_control(self, error, velocity, now):
        if self.prev_time is None:
            dt, derivative = 0.0, 0.0
        else:
            dt = now - self.prev_time
            derivative = (error - self.prev_error) / dt if dt > 1e-6 else 0.0
            derivative = float(np.clip(derivative, -self.derivative_limit, self.derivative_limit))
        if dt > 0.0:
            self.integral = float(np.clip(self.integral + error * dt, -self.integral_limit, self.integral_limit))
        angle = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.error = error
        self.prev_error = error
        self.prev_time = now
        return self._cmd(angle, velocity)

    def _cmd(self, angle, velocity):
        return (float(np.clip(angle, -self.max_steering_angle, self.max_steering_angle)), float(velocity))

    def _finish_left_turn(self, now, reason):
        self.mode = 'NORMAL'
        self.turn_started_at = None
        self.turn_yaw_start = None
        self.turn_recover_frames = 0
        self.turn_cooldown_until = now + 2.0
        self.left_turn_ready = False
        self.turn_rearm_count = 0
        self.left_turn_count = 0
        self._reset_pid()
        self.last_event = f'LEFT TURN END ({reason})'

    def step(self, ranges, angle_min, angle_increment, range_min, range_max, yaw, now):
        """Return (steering_rad, speed_mps). now must be SIMULATION seconds."""
        ranges = np.asarray(ranges, dtype=float)
        self.angle_min = float(angle_min)
        self.angle_increment = float(angle_increment)
        self.angle_max = self.angle_min + self.angle_increment * max(len(ranges) - 1, 0)
        self.range_min = float(range_min)
        self.range_max = float(range_max)
        self.yaw = None if yaw is None else float(yaw)
        now = float(now)
        if len(ranges) == 0 or self.turn_failed:
            return self._cmd(0.0, 0.0)
        front = self._get_range(ranges, 0.0)
        left45 = self._get_range(ranges, math.radians(45.0))
        left85 = self._get_range(ranges, math.radians(85.0))
        right85 = self._get_range(ranges, math.radians(-85.0))
        self.front_distance = float(np.median([self._get_range(ranges, math.radians(a)) for a in (-10, -5, 0, 5, 10)]))
        if self.mode == 'TURN_LEFT':
            elapsed = now - self.turn_started_at
            yaw_delta = None
            if self.turn_yaw_start is not None and self.yaw is not None:
                yaw_delta = math.atan2(math.sin(self.yaw - self.turn_yaw_start), math.cos(self.yaw - self.turn_yaw_start))
            yaw_done = yaw_delta is not None and yaw_delta >= self.turn_target_yaw
            short_arc_done = elapsed >= self.turn_arc_max_seconds
            if yaw_done or short_arc_done:
                reason = f'yaw={math.degrees(yaw_delta):.1f}deg' if yaw_done else f'short-arc timer={elapsed:.2f}s (yaw not confirmed)'
                self._finish_left_turn(now, reason)
            elif self.front_distance < 0.35:
                self.turn_failed = True
                self.last_event = 'LEFT TURN FRONT TOO CLOSE'
                return self._cmd(0.0, 0.0)
            else:
                return self._cmd(self.left_turn_steer, self.left_turn_speed)
        error = self._get_error(ranges, self.desired_distance, now)
        if self.passed_gap and not self.left_turn_ready and now >= self.turn_cooldown_until:
            if left85 < 1.6 and right85 < 1.8:
                self.turn_rearm_count += 1
            else:
                self.turn_rearm_count = 0
            if self.turn_rearm_count >= 8:
                self.left_turn_ready = True
                self.turn_rearm_count = 0
                self.last_event = 'LEFT TURN REARMED'
        early_opening = left85 > 7.0 and 1.5 <= right85 < 4.6 and left45 > 2.5
        late_opening = left85 > 3.0 and 0.3 < right85 < 1.5 and left45 > 1.2
        left_turn_candidate = (
            self.passed_gap and self.left_turn_ready and now >= self.turn_cooldown_until
            and self.first_gap_seen_at is not None and now - self.first_gap_seen_at >= 0.35
            and front > 2.5 and (early_opening or late_opening)
        )
        self.left_turn_count = self.left_turn_count + 1 if left_turn_candidate else 0
        if self.left_turn_count >= 4:
            self.mode = 'TURN_LEFT'
            self.turn_started_at = now
            self.turn_yaw_start = self.yaw
            self.turn_recover_frames = 0
            self.left_turn_count = 0
            self._reset_pid()
            self.last_event = 'LEFT TURN START'
            return self._cmd(self.left_turn_steer, self.left_turn_speed)
        abs_error = abs(error)
        if self.side_opening or self.front_distance < self.corner_front_distance:
            velocity = 0.8
        elif abs_error < 0.1:
            velocity = 1.8
        elif abs_error < 0.3:
            velocity = 1.4
        else:
            velocity = 1.0
        return self._pid_control(error, velocity, now)
