"""Pure, testable section selector and conservative LiDAR guard."""
from dataclasses import dataclass
from enum import Enum
import math

import numpy as np

from .scan_guard import BeamCoverage, footprint_observed


DIRECT_SAC_FORWARD_COVERAGE_MIN = 0.20
COLLISION_ESCAPE_SPEED = 0.40
COLLISION_ESCAPE_STEER_DEG = 16.0
COLLISION_ESCAPE_CLEAR_DISTANCE = 0.35


class LaneState(str, Enum):
    BOTH = 'BOTH_LANES'
    ESTIMATED = 'ESTIMATED'
    LOST = 'NO_LANE'


class CameraReason(str, Enum):
    TRACKING = 'TRACKING'
    NO_LANE = 'NO_LANE'
    WAIT_FRAME = 'WAIT_FRAME'
    STALE = 'CAMERA_STALE'
    INVALID_FRAME = 'INVALID_FRAME'
    INVALID_STEERING = 'INVALID_STEERING'
    INVALID_PATH = 'INVALID_PATH'
    SAFETY_STOP = 'CAMERA_SAFETY_STOP'
    LEGACY = 'LEGACY_UNVERIFIED'


def parse_lane_state(data):
    try:
        return LaneState(data.partition('|')[0].strip())
    except ValueError:
        return None


def stamp_is_fresh(stamp_ns, ros_now_ns, timeout):
    return (
        ros_now_ns is not None and stamp_ns > 0
        and -50_000_000 <= ros_now_ns - stamp_ns <= timeout * 1e9
    )


@dataclass(frozen=True)
class SampleTime:
    received: float
    stamp_ns: int | None = None

    def fresh(self, now, timeout, ros_now_ns=None):
        return 0 <= now - self.received <= timeout and (
            self.stamp_ns is None or stamp_is_fresh(self.stamp_ns, ros_now_ns, timeout)
        )

    def gap_from(self, previous):
        gap = self.received - previous.received
        if previous.stamp_ns is not None and self.stamp_ns is not None:
            gap = max(gap, (self.stamp_ns - previous.stamp_ns) / 1e9)
        return gap


@dataclass(frozen=True)
class Config:
    confirm_s: float = .30
    sensor_timeout: float = .30
    command_timeout: float = .25
    camera_command_timeout: float = .20
    odom_timeout: float = .20
    wall_range: float = 1.0
    wall_length: float = .40
    wall_angle_min_deg: float = 30.0
    wall_angle_max_deg: float = 90.0
    wall_cluster_gap: float = .12
    wall_gap_deg: float = 3.0
    wall_min_points: int = 5
    coverage_min: float = .65
    allow_estimated_entry: bool = False
    allow_lidar_without_camera: bool = False
    camera_track: bool = False
    transition_s: float = .30
    transition_factor: float = .80
    camera_approach_speed: float = 0.0
    steering_rate_deg_s: float = 100.0
    controller_steer_rate: float = .80
    steering_max: float = .35
    speed_max: float = 1.0
    reduce_lidar_speed_on_blockage: bool = False
    lidar_speed_recovery_accel: float = .60
    lidar_min_running_speed: float = 0.
    recovery_speed: float = .50
    recovery_distance: float = 1.0
    recovery_slow_distance: float = .60
    recovery_steer_deg: float = 10.0
    brake_decel: float = .80  # assumption, NOT a measured braking guarantee
    brake_latency: float = .20
    brake_margin: float = .10
    wheelbase: float = .3302
    lidar_offset: float = .20
    lidar_yaw_deg: float = 0.0
    car_front: float = .36
    car_rear: float = .24
    car_half_width: float = .20
    guard_margin: float = .035
    allow_positive_inf: bool = False
    standstill_speed: float = .02
    telemetry_timeout: float = .30

    def __post_init__(self):
        for name, value in vars(self).items():
            if isinstance(value, bool) or (name in ('lidar_min_running_speed', 'camera_approach_speed') and value == 0.):
                continue
            if not math.isfinite(value) or (name != 'lidar_yaw_deg' and value <= 0):
                raise ValueError(f'invalid parameter {name}')
        if not (0 < self.transition_factor <= 1 and 0 < self.coverage_min <= 1
                and 0 < self.wall_angle_min_deg < self.wall_angle_max_deg <= 90
                and self.recovery_speed <= self.speed_max
                and self.lidar_min_running_speed <= self.speed_max
                and self.camera_approach_speed <= self.speed_max
                and self.brake_margin < self.recovery_distance
                and self.recovery_slow_distance < self.recovery_distance
                and self.steering_max < math.pi/2
                and -self.car_rear < self.lidar_offset < self.car_front):
            raise ValueError('invalid parameter relationship')


class Evidence:
    """Debounce only on distinct received samples, never on control timer ticks."""
    def __init__(self, duration):
        self.duration = duration
        self.raw = None
        self.stable = None
        self.since = None
        self.last = None

    def push(self, value, now, max_gap, stamp_ns=None):
        sample = SampleTime(now, stamp_ns)
        if self.last is not None:
            if now <= self.last.received:
                return False
            if stamp_ns is not None and self.last.stamp_ns is not None and stamp_ns <= self.last.stamp_ns:
                return False
        if self.last is None or sample.gap_from(self.last) > max_gap:
            self.stable = self.raw = self.since = None
        if value != self.raw or self.since is None:
            self.raw, self.since = value, sample
            self.stable = None
        self.last = sample
        if value is None:
            self.stable = None
        else:
            elapsed = now - self.since.received
            if stamp_ns is not None and self.since.stamp_ns is not None:
                elapsed = min(elapsed, (stamp_ns - self.since.stamp_ns) / 1e9)
            if elapsed >= self.duration - 1e-9:
                self.stable = value
        return True

    def fresh(self, now, timeout, ros_now_ns=None):
        return self.last is not None and self.last.fresh(now, timeout, ros_now_ns)

    def confirmed(self):
        return self.raw is not None and self.stable == self.raw


@dataclass
class ScanView:
    healthy: bool
    walls: int
    x: np.ndarray
    y: np.ndarray
    coverage: BeamCoverage | None = None
    sector_coverage: tuple[float, ...] = ()
    zero_beams: int = 0
    raw_valid_beams: int = 0
    bridged_beams: int = 0

    @property
    def partial(self):
        return not self.healthy and self.coverage is not None and self.x.size > 0


def scan_view(ranges, angle_min, angle_increment, range_min, range_max, cfg, *, zero_as_clear=False):
    """Input angles are in ROS convention (+left); calibrated yaw relative to car."""
    empty = ScanView(False, 0, np.empty(0), np.empty(0))
    r = np.asarray(ranges, dtype=float)
    if (r.ndim != 1 or r.size < 10 or not all(map(math.isfinite,
            (angle_min, angle_increment, range_min, range_max)))
            or angle_increment == 0 or abs(angle_increment) * (r.size - 1) > math.tau + 1e-6
            or range_min < 0 or range_max <= max(.05, range_min, cfg.wall_range)):
        return empty
    a = angle_min + np.arange(r.size)*angle_increment + math.radians(cfg.lidar_yaw_deg)
    a = (a+math.pi) % (2*math.pi)-math.pi
    order = np.argsort(a)
    a, r = a[order], r[order]
    good = np.isfinite(r) & (r >= max(.05, range_min)) & (r <= range_max)
    # Estimate a single missing ray only between nearby returns on a continuous surface.
    # Use the nearer range so this interpolation cannot extend either neighbour.
    zero_beams = int(np.count_nonzero(r == 0.))
    bridge = (~good[1:-1] & good[:-2] & good[2:]
              & (np.diff(a)[:-1] <= 1.01 * abs(angle_increment))
              & (np.diff(a)[1:] <= 1.01 * abs(angle_increment)))
    holes = np.flatnonzero(bridge) + 1
    holes = holes[(np.abs(r[holes-1] - r[holes+1]) <= .05)
                  & (2 * abs(angle_increment) * np.maximum(r[holes-1], r[holes+1]) <= .03)]
    raw_valid_beams = int(good.sum())
    r[holes] = np.minimum(r[holes-1], r[holes+1])
    good[holes] = True
    known = good | (np.isposinf(r) & cfg.allow_positive_inf)
    coverage_ranges = r
    if zero_as_clear:
        zero_returns = r == 0.
        known |= zero_returns
        coverage_ranges = np.where(zero_returns, range_max, r)
    coverage = BeamCoverage(a, coverage_ranges, known, angle_increment, max(.05, range_min), range_max)
    lo, hi = map(math.radians, (cfg.wall_angle_min_deg, cfg.wall_angle_max_deg))
    sectors = [(lo, hi), (-hi, -lo), (-lo, lo)]
    masks = [(a >= low-1e-8) & (a <= high+1e-8) for low, high in sectors]
    for (low, high), mask in zip(sectors, masks):
        expected = (high-low)/abs(angle_increment)
        if mask.sum() < max(3, expected*.85):
            return empty
    sector_coverage = tuple(float(known[mask].mean()) for mask in masks)
    # All no-return scan cannot establish that the sensor is working.
    if not np.any(good):
        return ScanView(False, 0, empty.x, empty.y, coverage, sector_coverage, zero_beams, raw_valid_beams, len(holes))
    x, y = r[good]*np.cos(a[good])+cfg.lidar_offset, r[good]*np.sin(a[good])
    # Keep measured points for local guarding. Incomplete sector evidence cannot
    # establish that walls are absent or authorize a start, transition or recovery.
    if min(sector_coverage) < cfg.coverage_min:
        return ScanView(False, 0, x, y, coverage, sector_coverage, zero_beams, raw_valid_beams, len(holes))
    walls = 0
    for mask in masks[:2]:
        idx = np.flatnonzero(good & (r <= cfg.wall_range) & mask)
        if idx.size < cfg.wall_min_points:
            continue
        xx, yy = r[idx]*np.cos(a[idx]), r[idx]*np.sin(a[idx])
        cuts = np.flatnonzero((np.hypot(np.diff(xx), np.diff(yy)) > cfg.wall_cluster_gap)
                             | (np.diff(a[idx]) > math.radians(cfg.wall_gap_deg)))+1
        # Longitudinal extent, not simply number of beams: rejects most small boxes.
        for cluster in np.split(np.arange(idx.size), cuts):
            if cluster.size >= cfg.wall_min_points and np.ptp(xx[cluster]) >= cfg.wall_length:
                walls += 1
                break
    return ScanView(True, walls, x, y, coverage, sector_coverage, zero_beams, raw_valid_beams, len(holes))


@dataclass(frozen=True)
class Command:
    speed: float
    steer: float

    def valid(self):
        return math.isfinite(self.speed) and math.isfinite(self.steer) and self.speed >= 0


@dataclass(frozen=True)
class Output:
    mode: str
    state: str
    speed: float
    steer: float
    distance: float


def clamp(x, low, high):
    return max(low, min(high, x))


def braking_distance(v, cfg):
    v = max(0., v)
    return v*cfg.brake_latency + v*v/(2*cfg.brake_decel) + cfg.brake_margin


def clear_for(scan, steer, speed, cfg):
    return path_blockage(scan, steer, speed, cfg) is None


def path_blockage(scan, steer, speed, cfg, *, stationary=False, allow_partial=False,
                  require_observed_path=True, details=None, probe_distance=None):
    if scan is None or not (scan.healthy or (allow_partial and scan.partial)):
        return 'SCAN_INVALID'
    horizon = 0. if stationary else max(.15, braking_distance(speed, cfg))
    if probe_distance is not None:
        horizon = max(horizon, probe_distance)
    k = math.tan(steer)/cfg.wheelbase
    for s in np.linspace(0, horizon, max(2, math.ceil(horizon/.025)+1)):
        yaw = k*s
        px, py = ((math.sin(yaw)/k, (1-math.cos(yaw))/k)
                  if abs(k)>1e-6 else (s, 0.))
        dx, dy = scan.x-px, scan.y-py
        cosine, sine = math.cos(yaw), math.sin(yaw)
        along = dx*cosine+dy*sine
        side = -dx*sine+dy*cosine
        hits = (
            (along >= -cfg.car_rear - cfg.guard_margin)
            & (along <= cfg.car_front + cfg.guard_margin)
            & (np.abs(side) <= cfg.car_half_width + cfg.guard_margin)
        )
        if np.any(hits):
            if details is not None:
                indices = np.flatnonzero(hits)
                nearest = indices[np.argmin(np.hypot(
                    scan.x[indices] - cfg.lidar_offset, scan.y[indices],
                ))]
                details['blocking_y'] = float(scan.y[nearest])
            return 'COLLISION_GUARD'
        if (require_observed_path and scan.coverage is not None
                and not footprint_observed(scan.coverage, px, py, cosine, sine, cfg, details=details)):
            if details is not None:
                details['path_distance_m'] = round(float(s), 3)
            return 'PATH_UNOBSERVED'
    return None


class Selector:
    def __init__(self, cfg=Config(), *, direct_lidar=False, manual_only=False, check_observed_path=True,
                 diagnose_launch_paths=False, zero_as_clear=False):
        self.check_observed_path = check_observed_path
        self.diagnose_launch_paths = diagnose_launch_paths
        self.zero_as_clear = zero_as_clear
        self.launch_path_checks = []
        self.next_launch_path_report = -math.inf
        self.c = cfg
        self.direct_lidar = direct_lidar
        self.manual_only = manual_only
        self.lane = Evidence(0.15 if cfg.camera_track else cfg.confirm_s)
        self.wall = Evidence(cfg.confirm_s)
        self.mode = 'lidar'
        self.started = False
        self.scan = None
        self.cmd = {}
        self.last_t = None
        self.last_speed = self.last_steer = 0.
        self.estimated_steer = self.steering_uncertainty = 0.
        self.sweep_collision_y = None
        self.collision_escape_steer = None
        self.collision_escape_distance = 0.
        self.last_state = None
        self.normal_motion_mode = None
        self.camera_reason = None
        self.camera_safety_stop = False
        self.odom = None
        self.total = 0.
        self.last_tick_total = 0.
        self.loss_at = None
        self.loss_speed = self.loss_steer = 0.
        self.slowdown_speed = None
        self.exhausted = False
        self.transition_until = -math.inf
        self.transition_base = None
        self.estop = False
        self.odom_fault = False
        self.hardware_fault = None
        self.blocked_until = -math.inf

    def on_scan(self, view, now, stamp_ns=None):
        walls = view.walls if view.healthy else None
        if self.wall.push(walls, now, self.c.sensor_timeout, stamp_ns):
            self.scan = view

    def invalidate_scan(self):
        self.scan = None
        self.wall = Evidence(self.c.confirm_s)

    def on_lane(self, value, now):
        self.lane.push(value, now, self.c.sensor_timeout)

    def on_camera(self, reason, lane, command, now, stamp_ns=None):
        observed = reason in (CameraReason.TRACKING, CameraReason.NO_LANE)
        if not self.lane.push(lane if observed else None, now, self.c.camera_command_timeout, stamp_ns):
            return
        self.camera_reason = reason
        if reason == CameraReason.SAFETY_STOP:
            self.camera_safety_stop = True
        self.on_cmd('camera', command if reason == CameraReason.TRACKING else None, now, stamp_ns)

    def on_cmd(self, mode, value, now, stamp_ns=None):
        valid = value is not None and value.valid()
        self.cmd[mode] = (SampleTime(now, stamp_ns), value if valid else None)

    def on_odom(self, x, y, speed, now, stamp_ns=None):
        if not all(map(math.isfinite, (x, y, speed, now))) or abs(speed)>5.5:
            self.odom_fault = True
            self.odom = None
            return
        sample = SampleTime(now, stamp_ns)
        if self.odom is not None:
            previous, ox, oy, ov = self.odom
            if now <= previous.received:
                return
            dt = sample.gap_from(previous)
            d = math.hypot(x-ox, y-oy)
            if d > 4.3*dt+.15 or (dt>self.c.odom_timeout and self.started):
                self.odom_fault = True
                return
            self.total += max(d, (abs(speed)+abs(ov))*.5*dt)
            if self.collision_escape_steer is not None and self.last_state == 'RUN_LIDAR_HOLD_STEER':
                self.collision_escape_distance = max(0., self.collision_escape_distance + (speed + ov)*.5*dt)
        self.odom = (sample, x, y, speed)

    def get_cmd(self, mode, now, ros_now_ns=None):
        sample = self.cmd.get(mode)
        timeout = self.c.command_timeout
        if mode == 'camera':
            timeout = self.c.camera_command_timeout
        if sample and sample[0].fresh(now, timeout, ros_now_ns):
            return sample[1]
        return None

    def camera_entry(self, lane):
        return lane == LaneState.BOTH or (
            lane == LaneState.ESTIMATED and self.c.allow_estimated_entry
        )

    def output(self, state, speed=0., steer=None, *, collision_y=None, hold_collision_steer=False):
        holding_collision = hold_collision_steer and state in ('COLLISION_GUARD', 'CONTROLLER_STOP')
        if not holding_collision and state != 'RUN_LIDAR_HOLD_STEER':
            self.collision_escape_steer = None
            self.collision_escape_distance = 0.
        if state == 'COLLISION_GUARD' or holding_collision:
            lidar_track_recovery = self.zero_as_clear and self.mode == 'lidar' and holding_collision
            speed = COLLISION_ESCAPE_SPEED if not self.c.camera_track or lidar_track_recovery else 0.
            if self.collision_escape_steer is not None:
                steer = self.collision_escape_steer
            elif collision_y and holding_collision:
                current = self.estimated_steer
                # Positive LiDAR y and positive steering both point to the left.
                correction = math.copysign(math.radians(COLLISION_ESCAPE_STEER_DEG), collision_y)
                steer = clamp(current - correction, -self.c.steering_max, self.c.steering_max)
                if steer != current:
                    speed = 0.
            elif self.last_state == 'COLLISION_GUARD':
                steer = self.last_steer
            if holding_collision and steer is not None:
                self.collision_escape_steer = steer
            self.collision_escape_distance = 0.
        if steer is None:
            steer = self.last_steer
        self.last_speed, self.last_steer = speed, steer
        self.last_state = state
        if speed > 0 and state != 'RECOVERY':
            self.normal_motion_mode = self.mode
        distance = 0. if self.loss_at is None else max(0., self.total - self.loss_at)
        return Output(self.mode, state, speed, steer, distance)

    def begin_loss(self, last_total):
        if self.loss_at is None:
            self.loss_at = last_total
            self.loss_speed, self.loss_steer = self.last_speed, self.last_steer
            self.slowdown_speed = None
            self.exhausted = False

    def interrupt(self, state, last_total):
        if self.started:
            self.begin_loss(last_total)
            self.exhausted = True
        return self.output(state)

    def steering_sweep_blockage(self, desired, steer, speed, allow_partial, *, require_observed_path=True):
        c = self.c
        details = {}
        self.sweep_collision_y = None
        low = max(-c.steering_max, min(self.estimated_steer - self.steering_uncertainty,
                                      self.last_steer, steer, desired))
        high = min(c.steering_max, max(self.estimated_steer + self.steering_uncertainty,
                                       self.last_steer, steer, desired))
        count = math.ceil((high - low) / math.radians(5.)) + 1
        for angle in np.linspace(low, high, count):
            blockage = path_blockage(self.scan, angle, speed, c, allow_partial=allow_partial,
                                     require_observed_path=require_observed_path and self.check_observed_path,
                                     details=details)
            if blockage is not None:
                if blockage == 'COLLISION_GUARD':
                    self.sweep_collision_y = details.get('blocking_y')
                return blockage
        return None

    def report_launch_path(self, heading, speed, sweep_blockage, allow_partial):
        details = {}
        fixed_blockage = path_blockage(
            self.scan, heading, speed, self.c, allow_partial=allow_partial,
            require_observed_path=self.check_observed_path, details=details,
        )
        self.launch_path_checks.append(dict(
            heading_deg=round(math.degrees(heading), 1), speed_mps=round(speed, 3),
            sweep=sweep_blockage or 'CLEAR', fixed_heading=fixed_blockage or 'CLEAR', **details,
        ))

    def direct_lidar_motion(self, command, measured, dt, state):
        if command is None:
            return self.output('WAIT_FRESH_COMMAND')
        c = self.c
        desired = clamp(command.steer, -c.steering_max, c.steering_max)
        step = math.radians(c.steering_rate_deg_s) * dt
        steer = clamp(desired, self.last_steer - step, self.last_steer + step)
        if command.speed <= 0.:
            if state == 'RUN_SAC_DIRECT':
                return self.output('CONTROLLER_STOP')
            return self.output('MANUAL_WAIT', steer=steer)
        if self.manual_only:
            return self.output(state, min(command.speed, c.speed_max), steer)
        if self.scan is None or not self.scan.sector_coverage:
            return self.output('SCAN_COVERAGE_LOW')
        beams = self.scan.coverage
        if beams is None:
            return self.output('SCAN_COVERAGE_LOW')

        is_sac_auto = state == 'RUN_SAC_DIRECT'

        if not is_sac_auto:
            center = np.abs(beams.angles) <= math.radians(5.)
            turn = np.abs(beams.angles - desired) <= math.radians(5.)
            forward_sector_known = self.scan.sector_coverage[-1] >= .5
            turn_known = turn.any() and np.mean(beams.measured[turn]) >= .5
            if (not center.any()
                    or np.mean(beams.measured[center]) < DIRECT_SAC_FORWARD_COVERAGE_MIN
                    or not (forward_sector_known or turn_known)):
                return self.output('SCAN_COVERAGE_LOW')
        speed = min(command.speed, c.speed_max)
        if (state == 'RUN_SAC_DIRECT' and self.last_speed > 0.
                and self.last_state in ('RUN_SAC_DIRECT', 'RUN_SAC_DIRECT_LIMITED')):
            speed = min(speed, self.last_speed + c.lidar_speed_recovery_accel * dt)
        for fraction in (1., .75, .50, .25):
            candidate = speed * fraction
            blockage = self.steering_sweep_blockage(desired, steer, max(measured, candidate), True,
                                                   require_observed_path=is_sac_auto)
            if not blockage:
                self.started = True
                if candidate < command.speed and state == 'RUN_SAC_DIRECT':
                    state = 'RUN_SAC_DIRECT_LIMITED'
                return self.output(state, candidate, steer)
            if candidate <= measured:
                break
        collision_y = self.sweep_collision_y
        if (state == 'RUN_SAC_DIRECT' and blockage == 'COLLISION_GUARD'
                and getattr(self, 'check_observed_path', True)):
            escape_speed = .5 * c.speed_max
            escape_angle = min(c.steering_max, math.radians(8.))
            if abs(desired) < escape_angle:
                left, right = self.scan.sector_coverage[:2]
                first = escape_angle if left >= right else -escape_angle
                escape_headings = (first, -first)
            else:
                escape_headings = (-desired,)
            for heading in escape_headings:
                escape_steer = clamp(heading, self.last_steer - step, self.last_steer + step)
                if not self.steering_sweep_blockage(
                    heading, escape_steer, max(abs(measured), escape_speed), True,
                    require_observed_path=True,
                ):
                    self.started = True
                    return self.output('RUN_SAC_DIRECT_LIMITED', escape_speed, escape_steer)
        return self.output(blockage, collision_y=collision_y)

    def guarded_motion(self, state, speed, desired, measured, dt, now, *, allow_partial=False):
        c = self.c
        step = math.radians(c.steering_rate_deg_s) * dt
        if self.collision_escape_steer is not None and state == 'RUN_LIDAR' and speed > 0.:
            heading = self.collision_escape_steer
            escape_speed = min(speed, COLLISION_ESCAPE_SPEED)
            steer = clamp(heading, self.last_steer - step, self.last_steer + step)
            blockage = self.steering_sweep_blockage(
                heading, steer, max(abs(measured), escape_speed), allow_partial,
            )
            if blockage is not None:
                return self.output(blockage, steer=steer, hold_collision_steer=True)
            if self.collision_escape_distance < COLLISION_ESCAPE_CLEAR_DISTANCE:
                return self.output('RUN_LIDAR_HOLD_STEER', escape_speed, steer)
            self.collision_escape_steer = None
            self.collision_escape_distance = 0.
        steer = clamp(desired, self.last_steer - step, self.last_steer + step)
        min_running = c.lidar_min_running_speed if state == 'RUN_LIDAR' and not allow_partial else 0.
        if speed > 0. and min_running:
            speed = max(speed, min_running)
        recovering_speed = False
        if (state == 'RUN_LIDAR' and c.reduce_lidar_speed_on_blockage
                and self.last_state in ('RUN_LIDAR_SPEED_LIMITED', 'RUN_LIDAR_HOLD_STEER',
                                        'RUN_LIDAR_SPEED_RECOVERY')):
            recovery_limit = max(min_running, self.last_speed + c.lidar_speed_recovery_accel * dt)
            recovering_speed = speed > recovery_limit
            speed = min(speed, recovery_limit)
        if state == 'RUN_LIDAR' and speed > 0.:
            checked_speed = max(measured, speed)
            details = {}
            ahead = path_blockage(
                self.scan, desired, checked_speed, c,
                allow_partial=allow_partial,
                require_observed_path=False,
                details=details,
                probe_distance=braking_distance(checked_speed, c) + 0.35,
            )
            if ahead == 'COLLISION_GUARD':
                obstacle_y = details['blocking_y']
                # ROS uses positive y and steering angles for the left side.
                if True:
                    # Prefer the wider side ahead (left vs right), then fall back to the opposite side
                    sx, sy = self.scan.x, self.scan.y
                    fwd = (sx > 0.25) & (sx < 1.8)
                    l_pts = sy[fwd & (sy > 0.12)]
                    r_pts = -sy[fwd & (sy < -0.12)]
                    l_space = float(np.median(l_pts)) if l_pts.size >= 3 else 1.8
                    r_space = float(np.median(r_pts)) if r_pts.size >= 3 else 1.8
                    first_sign = 1.0 if l_space >= r_space else -1.0
                    found = False
                    for turn_sign in (first_sign, -first_sign):
                        for degrees in (4., 8., 12., 16., 20., 23.):
                            heading = clamp(
                                desired + turn_sign * math.radians(degrees),
                                -c.steering_max, c.steering_max,
                            )
                            candidate = clamp(heading, self.last_steer - step, self.last_steer + step)
                            if self.steering_sweep_blockage(
                                heading, candidate, checked_speed, allow_partial,
                            ) is None:
                                desired, steer = heading, candidate
                                found = True
                                break
                        if found:
                            break
                if False:
                    turn_sign = -math.copysign(1., obstacle_y)
                    for degrees in (4., 8., 12., 16., 20., 23.):
                        heading = clamp(
                            desired + turn_sign * math.radians(degrees),
                            -c.steering_max, c.steering_max,
                        )
                        candidate = clamp(heading, self.last_steer - step, self.last_steer + step)
                        if self.steering_sweep_blockage(
                            heading, candidate, checked_speed, allow_partial,
                        ) is None:
                            desired, steer = heading, candidate
                            break
        blockage = self.steering_sweep_blockage(desired, steer, max(measured, speed), allow_partial)
        collision_y = self.sweep_collision_y
        if blockage == 'COLLISION_GUARD' and state == 'RUN_LIDAR' and speed > 0.:
            checked_speed = max(measured, speed)
            # Any new heading still has to be reachable from the current steering.
            if self.steering_sweep_blockage(self.last_steer, self.last_steer, checked_speed, allow_partial) is None:
                direction = math.copysign(1., desired or self.last_steer)
                for degrees in (3., 6., 10., 14., 18., 22.):
                    magnitude = min(abs(desired) + math.radians(degrees), c.steering_max)
                    for heading in (direction * magnitude, -direction * magnitude):
                        candidate = clamp(heading, self.last_steer - step, self.last_steer + step)
                        if self.steering_sweep_blockage(heading, candidate, checked_speed, allow_partial) is None:
                            steer, blockage = candidate, None
                            break
                    if blockage is None or magnitude == c.steering_max:
                        break
        fallback_state = None
        fallback_speed, fallback_steer = 0., steer
        if (blockage == 'COLLISION_GUARD' and state == 'RUN_LIDAR'
                and c.reduce_lidar_speed_on_blockage and speed > 0.):
            limited_speed = min(speed, c.recovery_speed)
            checked_speed = max(abs(measured), limited_speed)
            away = -math.copysign(1., details.get('blocking_y', desired or 1.))
            headings = [self.last_steer, 0.]
            for degrees in (4., 8., 12., 16., 20., 23.):
                offset = away * math.radians(degrees)
                headings.extend((clamp(desired + offset, -c.steering_max, c.steering_max),
                                 clamp(desired - offset, -c.steering_max, c.steering_max)))
            for heading in dict.fromkeys(headings):
                candidate = clamp(heading, self.last_steer - step, self.last_steer + step)
                if self.steering_sweep_blockage(heading, candidate, checked_speed, allow_partial) is None:
                    fallback_state, fallback_speed, fallback_steer = 'RUN_LIDAR_HOLD_STEER', limited_speed, candidate
                    break
        if (fallback_state is None and blockage and state == 'RUN_LIDAR' and c.reduce_lidar_speed_on_blockage
                and speed > measured):
            # A shorter path is usable only if it still covers braking from
            # the measured speed and passes the same swept-footprint checks.
            for fraction in (.75, .50, .25):
                lower_speed = max(min_running, speed * fraction)
                if lower_speed >= speed:
                    break
                if not self.steering_sweep_blockage(desired, steer, max(measured, lower_speed), allow_partial):
                    fallback_state, fallback_speed = 'RUN_LIDAR_SPEED_LIMITED', lower_speed
                    break
                if lower_speed <= max(measured, min_running):
                    break
        if (fallback_state is None and blockage == 'PATH_UNOBSERVED' and state == 'RUN_LIDAR'
                and self.started and self.normal_motion_mode == 'lidar' and self.last_speed > 0):
            held = self.last_steer
            limited_speed = min(self.last_speed, speed, max(c.recovery_speed, min_running))
            if (limited_speed >= min_running
                    and self.steering_sweep_blockage(held, held, max(measured, limited_speed), False) is None):
                fallback_state, fallback_speed, fallback_steer = 'RUN_LIDAR_HOLD_STEER', limited_speed, held
        stopped_lidar = state == 'RUN_LIDAR' and speed > 0. and abs(measured) <= c.standstill_speed
        collision_restart = (
            stopped_lidar and fallback_state is None and self.zero_as_clear
            and blockage == 'COLLISION_GUARD'
            and path_blockage(self.scan, 0., 0., c, stationary=True, allow_partial=allow_partial) is None
        )
        if (fallback_state is None and stopped_lidar and (c.reduce_lidar_speed_on_blockage or min_running > 0.)
                and (blockage == 'PATH_UNOBSERVED' or collision_restart)):
            # Try lower-speed launch headings within the observed footprint.
            fallback_target = (min(speed, c.recovery_speed, .20) if collision_restart
                               else max(min_running, min(speed, c.recovery_speed)))
            report_paths = self.diagnose_launch_paths and now >= self.next_launch_path_report
            if report_paths:
                self.next_launch_path_report = now + 1.
            headings = []

            if self.scan is not None:
                lookahead = 0.60
                x, y = self.scan.x, self.scan.y
                ahead = (x >= 0.35) & (x <= 0.85)
                wall_band = (np.abs(y) >= c.car_half_width) & (np.abs(y) <= c.wall_range)
                left = ahead & wall_band & (y > 0.)
                right = ahead & wall_band & (y < 0.)

                if (np.count_nonzero(left) >= c.wall_min_points
                        and np.count_nonzero(right) >= c.wall_min_points
                        and np.ptp(x[left]) >= 0.20
                        and np.ptp(x[right]) >= 0.20):
                    left_y = float(np.median(y[left]))
                    right_y = float(np.median(y[right]))
                    min_width = 2.0 * (c.car_half_width + c.guard_margin)
                    if left_y - right_y > min_width:
                        center_y = (left_y + right_y) / 2.0
                        heading = math.atan2(
                            2.0 * c.wheelbase * center_y,
                            lookahead**2 + center_y**2,
                        )
                        headings.append(clamp(heading, -c.steering_max, c.steering_max))

            headings.append(0.0)
            for degrees in (5, -5, 10, -10, 15, -15, 20, -20):
                heading = math.radians(degrees)
                if abs(heading) <= c.steering_max:
                    headings.append(heading)

            for heading in headings:
                limited_steer = clamp(
                    heading, self.last_steer - step, self.last_steer + step,
                )
                checked_speed = max(measured, fallback_target)
                if collision_restart and path_blockage(
                    self.scan, heading, checked_speed, c, allow_partial=allow_partial,
                ) is not None:
                    continue
                candidate_blockage = self.steering_sweep_blockage(
                    heading, limited_steer, checked_speed, allow_partial,
                )
                if report_paths:
                    self.report_launch_path(heading, checked_speed, candidate_blockage, allow_partial)
                if candidate_blockage is None:
                    fallback_state = 'RUN_LIDAR_HOLD_STEER'
                    fallback_speed = fallback_target
                    fallback_steer = limited_steer
                    break
                if collision_restart:
                    # Steer at rest until the whole change in heading is clear at launch speed.
                    return self.output('WAIT_LIDAR_STEERING', steer=limited_steer)
        if (self.diagnose_launch_paths and state == 'RUN_LIDAR_PARTIAL_SCAN'
                and blockage == 'PATH_UNOBSERVED' and abs(measured) <= c.standstill_speed
                and now >= self.next_launch_path_report):
            self.next_launch_path_report = now + 1.
            self.report_launch_path(desired, max(measured, speed), blockage, allow_partial)
        if fallback_state is not None:
            # A verified fallback can satisfy the existing wait without restarting it.
            if now < self.blocked_until:
                return self.output('WAIT_CLEAR', steer=fallback_steer if abs(measured) <= c.standstill_speed else None)
            return self.output(fallback_state, fallback_speed, fallback_steer)
        if blockage is not None:
            self.blocked_until = now + c.confirm_s
            if self.loss_at is not None:
                self.exhausted = True
            elif abs(measured) <= c.standstill_speed and path_blockage(
                self.scan, steer, 0., c, stationary=True, allow_partial=allow_partial,
            ) is None:
                # Settle steering at rest before evaluating the swept path again.
                return self.output(blockage, steer=steer, collision_y=collision_y,
                                   hold_collision_steer=state == 'RUN_LIDAR')
            return self.output(blockage, steer=steer, collision_y=collision_y, hold_collision_steer=False)
        if now < self.blocked_until:
            return self.output('WAIT_CLEAR', steer=steer if abs(measured) <= c.standstill_speed else None)
        if recovering_speed:
            state = 'RUN_LIDAR_SPEED_RECOVERY'
        return self.output(state, speed, steer)

    def continue_on_partial_scan(self, command, lane, measured, dt, now, last_total):
        if (not self.started or self.last_speed <= 0 or self.loss_at is not None
                or self.normal_motion_mode != self.mode or now < self.transition_until
                or (self.mode == 'camera' and lane == LaneState.LOST)
                or command is None or command.speed <= 0):
            return self.interrupt('SCAN_COVERAGE_LOW', last_total)
        c = self.c
        desired = clamp(command.steer, -c.steering_max, c.steering_max)
        speed = min(self.last_speed, command.speed, c.speed_max, c.recovery_speed)
        if self.mode == 'lidar' and 0. < c.lidar_min_running_speed <= self.last_speed:
            # Incomplete side sectors alone need not interrupt an established
            # straight run if the entire braking footprint is still observed.
            floor = c.lidar_min_running_speed
            if (self.last_speed < floor or now < self.blocked_until
                    or self.steering_sweep_blockage(0., 0., max(measured, floor), True) is not None):
                return self.interrupt('SCAN_COVERAGE_LOW', last_total)
            return self.output('RUN_LIDAR_HOLD_STEER', floor, 0.)
        return self.guarded_motion('RUN_' + self.mode.upper() + '_PARTIAL_SCAN',
                                   speed, desired, measured, dt, now, allow_partial=True)

    def recover(self, command, measured, dt, now):
        c = self.c
        distance = self.total - self.loss_at
        if self.exhausted or distance + braking_distance(measured, c) >= c.recovery_distance:
            self.exhausted = True
            return self.output('RECOVERY_STOP')
        remaining = max(0., c.recovery_distance - distance - c.brake_margin)
        reaction = c.brake_decel * c.brake_latency
        braking_limit = math.sqrt(reaction**2 + 2 * c.brake_decel * remaining) - reaction
        limit = min(c.recovery_speed, self.loss_speed, self.last_speed, command.speed)
        if distance >= c.recovery_slow_distance:
            if self.slowdown_speed is None:
                self.slowdown_speed = limit
            fraction = (c.recovery_distance - distance) / (c.recovery_distance - c.recovery_slow_distance)
            limit = min(limit, self.slowdown_speed * fraction)
        speed = min(limit, braking_limit)
        if speed <= 0:
            self.exhausted = True
            return self.output('RECOVERY_STOP')
        offset = math.radians(c.recovery_steer_deg)
        desired = clamp(command.steer, self.loss_steer - offset, self.loss_steer + offset)
        desired = clamp(desired, -c.steering_max, c.steering_max)
        return self.guarded_motion('RECOVERY', speed, desired, measured, dt, now)

    def tick(self, now, ros_now_ns=None, telemetry_ready=True, controller_ready=True, steering=None, manual=None):
        c = self.c
        self.launch_path_checks.clear()
        dt = .05 if self.last_t is None else clamp(now-self.last_t, 0., .05)
        self.last_t = now
        if steering is None:
            lag_step = c.controller_steer_rate * dt
            self.estimated_steer = clamp(
                self.last_steer, self.estimated_steer - lag_step, self.estimated_steer + lag_step,
            )
            self.steering_uncertainty = 0.
        else:
            self.estimated_steer, self.steering_uncertainty = steering
        last_total = self.last_tick_total
        self.last_tick_total = self.total
        if self.estop:
            return self.output('ESTOP_LATCHED')
        if self.camera_safety_stop:
            return self.output(CameraReason.SAFETY_STOP.value)
        if self.hardware_fault:
            return self.output('HARDWARE_FAULT_LATCHED')
        if self.odom_fault:
            return self.output('ODOM_FAULT_LATCHED')
        if not telemetry_ready:
            return self.interrupt('WAIT_TELEMETRY', last_total)
        if not controller_ready:
            return self.interrupt('WAIT_CONTROLLER_ENABLE', last_total)
        if self.manual_only:
            return self.direct_lidar_motion(manual or Command(0., 0.), 0., dt, 'RUN_MANUAL')
        if not self.odom or not self.odom[0].fresh(now, c.odom_timeout, ros_now_ns):
            return self.interrupt('ODOM_STALE', last_total)
        if not self.wall.fresh(now, c.sensor_timeout, ros_now_ns):
            return self.interrupt('SCAN_STALE', last_total)
        if self.direct_lidar:
            command = manual if manual is not None else self.get_cmd('lidar', now, ros_now_ns)
            state = 'RUN_MANUAL' if manual is not None else 'RUN_SAC_DIRECT'
            return self.direct_lidar_motion(command, self.odom[3], dt, state)
        if manual is not None:
            m_steer = clamp(manual.steer, -c.steering_max, c.steering_max)
            if manual.speed <= 0:
                return self.output('MANUAL_WAIT', steer=m_steer)
            return self.output('RUN_MANUAL', min(manual.speed, c.speed_max), m_steer)
        lane_fresh = self.lane.fresh(now, c.camera_command_timeout, ros_now_ns)
        unavailable = (CameraReason.WAIT_FRAME, CameraReason.STALE, CameraReason.LEGACY)
        camera_missing = not lane_fresh or self.camera_reason in unavailable
        confirmed_corridor = self.wall.raw == 2 and self.wall.confirmed()
        tuned_track = c.camera_track and self.zero_as_clear
        lidar_available = self.mode == 'lidar' or (tuned_track and confirmed_corridor)
        track_with_walls = tuned_track and self.mode == 'lidar' and self.wall.raw in (1, 2)
        track_without_lane = (
            c.camera_track and (confirmed_corridor or (tuned_track and self.mode == 'lidar'))
            and self.camera_reason == CameraReason.NO_LANE
        )
        use_lidar_only = ((camera_missing or track_with_walls or track_without_lane)
                          and c.allow_lidar_without_camera and lidar_available
                          and (self.camera_reason in unavailable or self.camera_reason in (
                              None, CameraReason.TRACKING, CameraReason.NO_LANE,
                          )))
        if camera_missing and not use_lidar_only:
            if self.camera_reason in unavailable:
                return self.interrupt(self.camera_reason.value, last_total)
            if self.camera_reason is not None:
                return self.interrupt(CameraReason.STALE.value, last_total)
            return self.interrupt('LANE_STALE', last_total)
        walls, lane = self.wall.raw, LaneState.LOST if use_lidar_only else self.lane.raw
        measured = self.odom[3]
        command = self.get_cmd(self.mode, now, ros_now_ns)
        if c.camera_track and self.mode == 'lidar' and confirmed_corridor and command is None:
            # A fresh hybrid stop still takes precedence over the separate gap planner.
            gap = self.get_cmd('gap', now, ros_now_ns)
            if gap is not None:
                command = Command(min(gap.speed, 0.8), gap.steer)
        if walls is None and lane is not None and self.scan is not None and self.scan.partial:
            if (c.camera_track and not self.started and self.lane.confirmed() and self.camera_entry(lane)
                    and self.scan.sector_coverage and self.scan.sector_coverage[-1] >= c.coverage_min):
                camera = self.get_cmd('camera', now, ros_now_ns)
                if camera is not None and camera.speed > 0:
                    self.mode = 'camera'
                    result = self.guarded_motion(
                        'RUN_CAMERA_PARTIAL_SCAN', min(camera.speed, c.recovery_speed, c.speed_max),
                        clamp(camera.steer, -c.steering_max, c.steering_max), measured, dt, now,
                        allow_partial=True,
                    )
                    self.started = result.speed > 0
                    if not self.started:
                        self.mode = 'lidar'
                    return result
            if (use_lidar_only and self.last_speed == 0. and command is not None
                    and command.speed > 0. and abs(measured) <= c.standstill_speed):
                result = self.guarded_motion(
                    'RUN_LIDAR_PARTIAL_SCAN', min(command.speed, c.speed_max, c.recovery_speed),
                    clamp(command.steer, -c.steering_max, c.steering_max), measured, dt, now,
                    allow_partial=True,
                )
                if result.speed > 0.:
                    self.started = True
                    self.loss_at, self.exhausted = None, False
                return result
            return self.continue_on_partial_scan(command, lane, measured, dt, now, last_total)
        if walls is None or lane is None:
            invalid = self.camera_reason.value if self.camera_reason else 'LANE_INVALID'
            return self.interrupt('SCAN_INVALID' if walls is None else invalid, last_total)
        stable = self.wall.confirmed() and (self.lane.confirmed() or use_lidar_only)

        if not self.started:
            camera = self.get_cmd('camera', now, ros_now_ns) if self.camera_entry(lane) else None
            if stable and walls == 0 and camera is not None and camera.speed > 0:
                self.mode = 'camera'
                result = self.guarded_motion(
                    'RUN_CAMERA', min(camera.speed, c.speed_max),
                    clamp(camera.steer, -c.steering_max, c.steering_max), measured, dt, now,
                )
                self.started = result.speed > 0
                if not self.started:
                    self.mode = 'lidar'
                return result
            has_context = use_lidar_only or walls > 0 or (camera is not None and camera.speed > 0)
            if not (stable and has_context and command is not None and command.speed > 0):
                return self.output('WAIT_START_LIDAR')
            result = self.guarded_motion(
                'RUN_LIDAR', min(command.speed, c.speed_max),
                clamp(command.steer, -c.steering_max, c.steering_max), measured, dt, now,
            )
            self.started = result.speed > 0
            return result

        wanted = self.mode
        no_lane_turning_hold = (
            walls < 2 and lane == LaneState.LOST and abs(self.estimated_steer) >= 0.24
            and (self.loss_at is None or (now - self.loss_at) < 0.30)
        )
        if self.mode == 'camera' and self.wall.confirmed() and (
                walls == 2
                or (walls >= 1 and lane == LaneState.LOST and not no_lane_turning_hold)
                or (walls >= 1 and lane == LaneState.ESTIMATED and abs(self.estimated_steer) < 0.12)):
            wanted = 'lidar'
        elif self.mode == 'lidar' and walls == 0 and lane == LaneState.BOTH and self.wall.confirmed():
            wanted = 'camera'
        elif stable:
            if walls >= 1 and lane == LaneState.LOST:
                wanted = 'lidar'
            elif walls == 0 and self.camera_entry(lane):
                wanted = 'camera'
        if wanted != self.mode:
            target = self.get_cmd(wanted, now, ros_now_ns)
            if target is None or target.speed == 0:
                return self.interrupt('WAIT_TARGET_COMMAND', last_total)
            self.transition_base = self.last_speed if self.last_speed > 0 else math.inf
            if self.last_state == 'TRANSITION_' + self.mode.upper():
                self.transition_base /= c.transition_factor
            self.mode = wanted
            self.transition_until = now + c.transition_s
            self.loss_at, self.exhausted = None, False
            if wanted == 'camera':
                self.collision_escape_steer = None
                self.collision_escape_distance = 0.
                self.blocked_until = -math.inf
            if (command is None or command.speed == 0) and not (
                self.mode == 'lidar' and self.camera_reason == CameraReason.NO_LANE
            ):
                # Give the previous controller's stop one output tick before handing over.
                return self.output('TRANSITION_' + self.mode.upper() + '_STOP')
            command = target

        if self.mode == 'camera' and self.camera_reason == CameraReason.NO_LANE:
            self.begin_loss(last_total)
            if self.normal_motion_mode != 'camera':
                return self.interrupt('RECOVERY_STOP', last_total)
            if walls < 2 and abs(self.estimated_steer) >= 0.12:
                hold_cmd = Command(min(1.00, c.recovery_speed), self.estimated_steer)
                return self.recover(hold_cmd, measured, dt, now)
            lidar = self.get_cmd('lidar', now, ros_now_ns)
            if lidar is None:
                return self.interrupt('RECOVERY_LIDAR_COMMAND_INVALID', last_total)
            if lidar.speed == 0:
                return self.interrupt('RECOVERY_LIDAR_STOP', last_total)
            return self.recover(lidar, measured, dt, now)
        lidar_context = walls > 0 or (self.zero_as_clear and (use_lidar_only or tuned_track))
        if use_lidar_only and not lidar_context:
            return self.interrupt('WAIT_LIDAR_CONTEXT', last_total)
        if command is None:
            return self.interrupt('WAIT_FRESH_COMMAND', last_total)
        if command.speed == 0:
            if use_lidar_only and self.zero_as_clear and self.scan is not None and self.scan.healthy:
                details = {}
                path_blockage(self.scan, self.estimated_steer, max(abs(measured), COLLISION_ESCAPE_SPEED),
                              c, require_observed_path=False, details=details)
                return self.output('CONTROLLER_STOP', steer=self.estimated_steer,
                                   collision_y=details.get('blocking_y'), hold_collision_steer=True)
            return self.interrupt('CONTROLLER_STOP', last_total)

        supported = lidar_context if self.mode == 'lidar' else lane != LaneState.LOST
        if stable and supported:
            self.loss_at, self.exhausted = None, False
        elif not supported:
            self.begin_loss(last_total)
        if self.loss_at is not None:
            return self.recover(command, measured, dt, now)

        speed = min(command.speed, c.speed_max)
        desired = clamp(command.steer, -c.steering_max, c.steering_max)
        state = 'RUN_' + self.mode.upper()
        if now < self.transition_until:
            speed = min(speed, self.transition_base) * c.transition_factor
            state = 'TRANSITION_' + self.mode.upper()
        else:
            self.transition_base = None
        if self.mode == 'lidar':
            steer_mag = abs(desired)
            if steer_mag > 0.11:
                frac = min(1.0, (steer_mag - 0.11) / (0.28 - 0.11))
                speed = min(speed, c.speed_max - frac * max(0.0, c.speed_max - 2.30))
            if self.scan is not None and self.scan.x.size > 0:
                ahead = self.scan.x[(self.scan.x > 0.20) & (np.abs(self.scan.y) < 0.34)]
                if ahead.size > 0:
                    front_min = float(ahead.min())
                    if front_min < 1.90:
                        obs_frac = min(1.0, (1.90 - front_min) / (1.90 - 0.60))
                        speed = min(speed, c.speed_max - obs_frac * max(0.0, c.speed_max - 1.85))
        flip_active = (
            self.mode == 'camera'
            and lane == LaneState.ESTIMATED
            and abs(self.estimated_steer) >= 0.20
            and desired * self.estimated_steer < 0.0
            and abs(desired - self.estimated_steer) > 0.30
        )
        if flip_active:
            started = getattr(self, '_flip_guard_started', None)
            if started is None:
                self._flip_guard_started = now
                started = now
            if now - started <= 0.20:
                desired = self.estimated_steer
                speed = min(speed, 1.00)
                state = 'CAMERA_HOLD_FLIP_GUARD'
            else:
                self._flip_guard_started = None
        else:
            self._flip_guard_started = None
        if self.mode == 'camera' and state != 'CAMERA_HOLD_FLIP_GUARD':
            prev_ema = getattr(self, '_cam_steer_ema', None)
            if prev_ema is None or self.last_speed <= 0.05:
                prev_ema = self.estimated_steer
            if lane == LaneState.BOTH:
                # Continuous soft-knee stabilization (no 10-deg step jump) + single low-lag EMA
                mag = abs(desired)
                if mag <= 0.015:
                    desired = 0.0
                else:
                    scale = 0.65 + 0.35 * min(1.0, mag / 0.25)
                    desired = math.copysign((mag - 0.015) * scale, desired)
                alpha = 0.85
            else:
                entering = abs(desired) > abs(prev_ema) and (desired * prev_ema >= 0.0)
                alpha = 0.65 if entering else 0.90
            desired = alpha * desired + (1.0 - alpha) * prev_ema
            self._cam_steer_ema = desired
        elif self.mode == 'camera':
            self._cam_steer_ema = desired
        else:
            self._cam_steer_ema = None
        if self.mode == 'camera' and c.camera_approach_speed > 0.:
            steer_mag = abs(desired)
            if steer_mag > 0.14:
                frac = min(1.0, (steer_mag - 0.14) / (0.30 - 0.14))
                corner_cap = speed - frac * max(0.0, speed - 2.15)
                speed = min(speed, corner_cap)
            if lane == LaneState.ESTIMATED:
                speed = min(speed, 2.25)
        camera_seen = (lane != LaneState.LOST) and (self.camera_reason == CameraReason.TRACKING)
        if c.camera_approach_speed > 0. and camera_seen and (self.mode == 'lidar' or walls >= 1):
            speed = min(speed, c.camera_approach_speed)
            state = 'SLOW_CAMERA_APPROACH_' + self.mode.upper()
        return self.guarded_motion(state, speed, desired, measured, dt, now)
