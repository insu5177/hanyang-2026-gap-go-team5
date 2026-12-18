"""ROS-independent control math. Forward driving only; SI units unless noted."""
from dataclasses import dataclass
import math


def clip(value, lower, upper):
    return max(lower, min(value, upper))


def approach(value, target, max_step):
    return value + clip(target - value, -max_step, max_step)


@dataclass(frozen=True)
class Gains:
    kp: float = 3.0                 # A / (m/s)
    ki: float = 1.0                 # A / m
    ff_accel: float = 0.0           # A / (m/s^2), identify before enabling
    integral_max: float = 2.0       # A
    drive_max: float = 3.0          # A, example bench value, verify hardware
    running_assist: float = 0.0     # A of low-speed compensation, tapered near target
    startup_current: float = 0.0    # A; zero disables launch assist
    startup_first_current: float = 0.0  # A minimum for the first launch command
    startup_full_speed: float = 0.0  # m/s; below this target use the regular drive limit
    startup_release_on_motion: bool = False
    brake_max: float = 2.0          # A magnitude
    corner_min: float = 1.0         # A at/above corner_full
    corner_start: float = 0.08      # road wheel rad
    corner_full: float = 0.30       # road wheel rad
    corner_enabled: bool = True
    speed_max: float = 1.0
    accel_max: float = 0.5
    decel_max: float = 0.8
    current_slew: float = 10.0      # A/s; reductions to a new limit are immediate
    steering_max: float = 0.35
    steering_rate: float = 0.8      # rad/s
    stop_speed: float = 0.08
    stop_brake: float = 1.0

    def __post_init__(self):
        for value in vars(self).values():
            if not math.isfinite(value):
                raise ValueError('Non-finite controller parameter')
        positive = ('kp', 'drive_max', 'brake_max', 'speed_max', 'accel_max',
                    'decel_max', 'current_slew', 'steering_max', 'steering_rate', 'stop_speed')
        if any(getattr(self, key) <= 0 for key in positive):
            raise ValueError('Limits and kp must be positive')
        if min(self.ki, self.ff_accel, self.integral_max, self.corner_min, self.stop_brake,
               self.running_assist, self.startup_current, self.startup_first_current,
               self.startup_full_speed) < 0:
            raise ValueError('Gains and current magnitudes must be nonnegative')
        if not 0 <= self.corner_start < self.corner_full <= self.steering_max:
            raise ValueError('Invalid corner angle limits')
        if self.running_assist > self.drive_max:
            raise ValueError('Running assist exceeds drive limit')
        if self.corner_min > self.drive_max or self.stop_brake > self.brake_max:
            raise ValueError('Corner/stop currents exceed limits')


class SpeedController:
    def __init__(self, gains):
        self.g = gains
        self.reset()

    def reset(self, speed=0.0, steering=0.0):
        self.integral = 0.0
        self.speed_reference = max(0.0, speed)
        self.current = 0.0
        self.steering = steering
        self.launch_elapsed = None
        self.rolling_elapsed = 0.0
        self.rolling_since_ns = None
        self.launch_blending = False

    def launch_assist(self, target_speed, speed, dt, output, limit, tracking_output, feedback_stamp_ns=None):
        if not self.g.startup_current or target_speed == 0.0:
            self.launch_elapsed = None
            self.rolling_elapsed = 0.0
            self.rolling_since_ns = None
            self.launch_blending = False
            return output, limit
        confirm_motion = self.g.startup_release_on_motion
        first_command = self.launch_elapsed is None
        if first_command:
            self.launch_elapsed = 0.0 if speed <= self.g.stop_speed else 1.0
        if self.launch_elapsed < 1.0:
            self.launch_elapsed += dt
            rolling_speed = min(500.0 / 3334.0, 0.75 * target_speed)
            if speed < rolling_speed:
                self.rolling_elapsed = 0.0
                self.rolling_since_ns = None
            elif confirm_motion and feedback_stamp_ns is not None:
                # Reusing the same odometry message cannot confirm continued motion.
                if self.rolling_since_ns is None or feedback_stamp_ns < self.rolling_since_ns:
                    self.rolling_since_ns = feedback_stamp_ns
                self.rolling_elapsed = (feedback_stamp_ns - self.rolling_since_ns) / 1e9
            else:
                self.rolling_elapsed += dt
            if speed >= target_speed:
                if confirm_motion and not self.launch_blending and self.rolling_elapsed < 0.10:
                    return tracking_output, limit
                self.launch_elapsed = 1.0
            elif not self.launch_blending and self.rolling_elapsed >= 0.10:
                if not confirm_motion:
                    self.launch_elapsed = 1.0
                self.launch_blending = True
            elif not self.launch_blending and self.launch_elapsed < 1.0:
                peak = self.g.startup_current
                if target_speed < self.g.startup_full_speed:
                    peak = min(peak, self.g.drive_max)
                current = approach(max(0.0, self.current), peak, 160.0 * dt)
                if first_command:
                    current = max(current, min(peak, self.g.startup_first_current))
                return current, peak
        if confirm_motion and self.launch_elapsed >= 1.0:
            self.launch_blending = False
        if self.launch_blending:
            running_limit = limit if confirm_motion else self.g.drive_max
            if speed < target_speed:
                output = max(output, self.current - 64.0 * dt)
                limit = max(limit, output)
            self.launch_blending = output > running_limit
            if confirm_motion and not self.launch_blending:
                self.launch_elapsed = 1.0
        return output, limit

    def step(self, target_speed, target_steering, speed, dt, *, feedback_stamp_ns=None):
        if not all(math.isfinite(x) for x in (target_speed, target_steering, speed, dt)):
            raise ValueError('Invalid reference or feedback')
        if dt <= 0 or target_speed < 0:
            raise ValueError('Positive dt and forward reference required')
        g = self.g
        target_speed = min(target_speed, g.speed_max)
        target_steering = clip(target_steering, -g.steering_max, g.steering_max)
        self.steering = approach(self.steering, target_steering, g.steering_rate * dt)
        previous = self.speed_reference
        if g.startup_release_on_motion and self.launch_elapsed is None and 0.0 < speed < target_speed:
            previous = max(previous, speed)
        rate = g.accel_max if target_speed > previous else g.decel_max
        self.speed_reference = approach(previous, target_speed, rate * dt)
        accel_reference = (self.speed_reference - previous) / dt
        # Protect both corner entry and exit despite commanded servo slew.
        angle = max(abs(target_steering), abs(self.steering))
        fraction = clip((angle - g.corner_start) / (g.corner_full - g.corner_start), 0.0, 1.0)
        limit = g.drive_max
        if g.corner_enabled:
            limit -= fraction * (g.drive_max - g.corner_min)
        error = self.speed_reference - speed
        feedforward = g.ff_accel * accel_reference
        if target_speed > 0.0 and error > 0.0:
            feedforward += g.running_assist * clip(error / max(0.15, 0.5 * target_speed), 0.0, 1.0)
        requested = g.kp * error + self.integral + feedforward
        limited = clip(requested, -g.brake_max, limit)
        output = approach(self.current, limited, g.current_slew * dt)
        output = clip(output, -g.brake_max, limit)
        output, limit = self.launch_assist(target_speed, speed, dt, output, limit, limited, feedback_stamp_ns)
        if g.startup_release_on_motion and 0.0 < target_speed <= speed:
            output = min(output, limited, 0.0)
        # Conditional integration includes both amplitude and slew saturation.
        if output <= g.drive_max and (abs(requested - output) < 1e-9 or error * (requested - output) < 0):
            self.integral = clip(self.integral + g.ki * error * dt,
                                 -g.integral_max, g.integral_max)
        # Explicit zero-speed policy: brake moving car, release near standstill.
        # No hill hold. Same release/brake policy must be tested on the real car.
        if target_speed == 0.0:
            self.integral = 0.0
            output = -g.stop_brake if speed > g.stop_speed else 0.0
            if speed <= g.stop_speed:
                self.speed_reference = 0.0
        self.current = output
        return dict(target_speed=target_speed, speed_reference=self.speed_reference,
                    measured_speed=speed, error=error, integral=self.integral,
                    ff_current=feedforward, raw_current=requested,
                    signed_current=output, drive_limit=limit,
                    drive_current=max(0.0, output), brake_current=max(0.0, -output),
                    steering=self.steering, target_steering=target_steering)


class EnableGate:
    """Require a fresh rising enable after any input fault; no automatic restart."""
    def __init__(self, timeout, reference_grace=0.0):
        self.reference_grace = reference_grace
        self.reference_missing_since = None
        self.timeout = timeout
        self.last_enable = None
        self.level = False
        self.armed = False
        self.reason = 'await_enable'

    def enable(self, value, now):
        rising = bool(value) and not self.level
        self.level = bool(value)
        self.last_enable = now
        if not value:
            self.armed = False
            self.reason = 'disabled'
        elif rising:
            self.armed = True

    def check(self, now, input_error):
        error = input_error
        if self.last_enable is None or now - self.last_enable > self.timeout:
            error = 'enable_timeout'
        if not self.level:
            error = 'disabled'
        if error in ('reference_invalid_or_timeout', 'reference_stamp_expired') and self.armed:
            if self.reference_missing_since is None:
                self.reference_missing_since = now
            if now - self.reference_missing_since < self.reference_grace:
                self.reason = error
                return False
        else:
            self.reference_missing_since = None
        if error:
            self.armed = False
            self.reason = error
        elif self.armed:
            self.reason = 'active'
        return self.armed


def follow_path(points, x, y, yaw, speed, wheelbase, lookahead_min,
                lookahead_max, lookahead_time, lateral_accel_max, decel_max,
                speed_max, goal_tolerance, max_path_distance):
    """Ordered open/local path. Segment projection + arc length target interpolation.

    Do not pass an entire self-intersecting raceline; select a forward local
    horizon upstream. Path endpoint is a stop point.
    """
    if len(points) < 2 or not all(math.isfinite(v) for p in points for v in p):
        raise ValueError('Path requires at least two finite points')
    segments = []
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-6:
            continue
        t = clip(((x-a[0])*dx + (y-a[1])*dy) / length**2, 0, 1)
        px, py = a[0]+t*dx, a[1]+t*dy
        segments.append((math.hypot(x-px, y-py), i, t, length, px, py))
    if not segments:
        raise ValueError('Degenerate path')
    distance, index, t, length, px, py = min(segments)
    if distance > max_path_distance:
        raise ValueError('Path too far from vehicle')
    remaining = (1-t)*length
    remaining += sum(math.dist(a, b) for a, b in zip(points[index+1:], points[index+2:]))
    lookahead = clip(lookahead_min + lookahead_time * abs(speed), lookahead_min, lookahead_max)
    target = points[-1]
    start = (px, py)
    budget = lookahead
    for end in points[index+1:]:
        segment_length = math.dist(start, end)
        if segment_length >= budget and segment_length > 0:
            ratio = budget / segment_length
            target = (start[0]+ratio*(end[0]-start[0]), start[1]+ratio*(end[1]-start[1]))
            break
        budget -= segment_length
        start = end
    dx, dy = target[0]-x, target[1]-y
    forward = math.cos(yaw)*dx + math.sin(yaw)*dy
    lateral = -math.sin(yaw)*dx + math.cos(yaw)*dy
    squared_distance = dx*dx + dy*dy
    if remaining <= goal_tolerance:
        return 0.0, 0.0
    if forward <= 0 or squared_distance < 1e-8:
        raise ValueError('Lookahead point is behind vehicle')
    curvature = 2*lateral/squared_distance
    steering = math.atan(wheelbase*curvature)
    # Bound speed by forward geometry, not just the PP target curvature.
    max_curvature = abs(curvature)
    horizon = max(lookahead, speed*speed/(2*decel_max) + lookahead)
    travelled = 0.0
    for a, b, c in zip(points[index:], points[index+1:], points[index+2:]):
        ab, bc, ac = math.dist(a,b), math.dist(b,c), math.dist(a,c)
        denominator = ab*bc*ac
        if denominator > 1e-9:
            cross = (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
            max_curvature = max(max_curvature, 2*abs(cross)/denominator)
        travelled += ab
        if travelled >= horizon:
            break
    corner_speed = math.sqrt(lateral_accel_max/max(max_curvature, 1e-6))
    goal_speed = math.sqrt(2*decel_max*max(0.0, remaining-goal_tolerance))
    return min(speed_max, corner_speed, goal_speed), steering
