"""Steering path eligibility and target transition for the corner profile."""

import math


STEERING_PATH_MODES = frozenset({'BOTH_LANES', 'ESTIMATED', 'CORNER_PATH'})


class CornerTargetTransition:
    def __init__(self, pixels_per_second=240.0, max_lag_pixels=24.0):
        self.rate = pixels_per_second
        self.max_lag = max_lag_pixels
        self.reset()

    def reset(self):
        self.x = None
        self.stamp = None
        self.was_estimated = False
        self.recovering = False

    def update(self, raw_x, status, stamp):
        estimated = status == 'ESTIMATED'
        if self.x is not None and 0 < stamp - self.stamp <= 0.22:
            self.recovering = not estimated and (self.recovering or self.was_estimated)
            if self.recovering:
                limit = self.rate * (stamp - self.stamp)
                delta = raw_x - self.x
                if abs(delta) > limit:
                    limited_x = self.x + max(-limit, min(limit, delta))
                    # Preserve prompt response if the observed target turns quickly.
                    correction = max(-self.max_lag, min(self.max_lag, raw_x - limited_x))
                    raw_x -= correction
                else:
                    self.recovering = False
        elif self.x is None or stamp != self.stamp:
            self.recovering = False
        self.x, self.stamp, self.was_estimated = raw_x, stamp, estimated
        return raw_x


class CornerDriveCommand:
    """Convert a fresh camera path using the supplied speed and steering scale."""

    def __init__(self, speed, steering_limit):
        if not math.isfinite(speed) or speed < 0.0:
            raise ValueError('lane_speed must be finite and nonnegative')
        if not math.isfinite(steering_limit) or steering_limit < 0.0:
            raise ValueError('lane_steering_limit must be finite and nonnegative')
        if speed > 0.0 and steering_limit == 0.0:
            raise ValueError('lane_speed requires the vehicle lane_steering_limit in radians')
        self.speed = speed
        self.steering_limit = steering_limit
        self.transition = CornerTargetTransition()

    def update(self, centers, mode, stamp, now):
        if (not centers or mode not in STEERING_PATH_MODES or stamp <= 0
                or not -0.05 <= now - stamp <= 5.0):
            self.transition.reset()
            return 0.0, 0.0
        if mode == 'CORNER_PATH':
            self.transition.reset()
            return self.corner_command(centers)
        target, _ = min(centers, key=lambda point: abs(point[1] - 350.0))
        if not math.isfinite(target) or not 0.0 <= target < 960.0:
            self.transition.reset()
            return 0.0, 0.0
        target = self.transition.update(target, mode, stamp)
        # Image x increases rightward. Ackermann angle is positive to the left.
        turn = (480.0 - target) / 480.0
        return self.speed, self.steering_limit * turn

    def corner_command(self, centers):
        """Use ordered path heading and bend, bounded by the existing angle limit.

        This is image-space steering, not a metric vehicle curvature estimate.
        The measured vehicle steering scale remains the final actuator limit.
        """
        if len(centers) < 8:
            return 0.0, 0.0
        if any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in centers):
            return 0.0, 0.0
        if any(not (-240 <= x <= 1200 and 0 <= y < 600) for x, y in centers):
            return 0.0, 0.0
        distance = 0.0
        selected = 1
        for index, (a, b) in enumerate(zip(centers, centers[1:]), start=1):
            step = math.dist(a, b)
            if step > 80:
                return 0.0, 0.0
            distance += step
            selected = index
            if distance >= 220:
                break
        if distance < 80:
            return 0.0, 0.0
        x, y = centers[selected]
        if 600 - y < 40:
            return 0.0, 0.0
        start = centers[0]
        heading = math.atan2(start[0] - x, start[1] - y)
        a, b = centers[0], centers[min(3, len(centers) - 1)]
        initial = math.atan2(a[0] - b[0], a[1] - b[1])
        bend = math.atan2(math.sin(heading - initial), math.cos(heading - initial))
        normalized = (480 - x) / 480 + heading / (math.pi / 2) + .5 * bend / (math.pi / 2)
        turn = max(-1.0, min(1.0, normalized))
        speed = self.speed * max(.4, 1.0 - .6 * abs(turn))
        return speed, self.steering_limit * turn
