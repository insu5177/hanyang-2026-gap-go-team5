"""Single-frame camera contracts for the adapter and selector."""

from dataclasses import dataclass
import json
import math

from .core import CameraReason, Command, LaneState, SampleTime, stamp_is_fresh


STOPPED = Command(0., 0.)
PATH_STATES = {'VALID_PATH', 'INVALID_PATH', 'SAFETY_STOP'}


@dataclass(frozen=True)
class CameraConfig:
    speed: float = .30
    steering_max_rad: float = .35
    lane_timeout: float = .30
    following_timeout: float = .20
    steer_bias_rad: float = 0.0

    def __post_init__(self):
        if not all(map(math.isfinite, vars(self).values())):
            raise ValueError('Camera parameters must be finite')
        if self.speed < 0 or not 0 < self.steering_max_rad < math.pi / 2:
            raise ValueError('Invalid camera speed or steering limit')
        if not 0 < self.following_timeout <= self.lane_timeout:
            raise ValueError('Invalid camera timeouts')


def check_identity(stamp_ns, frame_id):
    if type(stamp_ns) is not int or stamp_ns <= 0 or not isinstance(frame_id, str) or not frame_id.strip():
        raise ValueError('Camera source needs a positive stamp and frame_id')


@dataclass(frozen=True)
class CameraFrame:
    stamp_ns: int
    frame_id: str
    lane: LaneState
    path: str
    normalized: float | None = None
    speed_scale: float = 1.

    def encode(self):
        return json.dumps(vars(self), allow_nan=False)

    @classmethod
    def decode(cls, data):
        frame = cls(**json.loads(data))
        check_identity(frame.stamp_ns, frame.frame_id)
        if frame.path not in PATH_STATES:
            raise ValueError('Unknown camera path state')
        if (type(frame.speed_scale) not in (int, float)
                or not math.isfinite(frame.speed_scale) or not 0. < frame.speed_scale <= 1.):
            raise ValueError('Invalid camera speed scale')
        return cls(frame.stamp_ns, frame.frame_id, LaneState(frame.lane), frame.path,
                   frame.normalized, frame.speed_scale)


@dataclass(frozen=True)
class CameraResult:
    reason: CameraReason
    command: Command = STOPPED
    lane: LaneState | None = None
    stamp_ns: int | None = None
    frame_id: str = ''

    def encode(self, published_ns):
        return json.dumps({
            'published_ns': published_ns, 'reason': self.reason, 'lane': self.lane,
            'stamp_ns': self.stamp_ns, 'frame_id': self.frame_id,
            'speed': self.command.speed, 'steer': self.command.steer,
        }, allow_nan=False)

    @classmethod
    def decode(cls, data):
        values = json.loads(data)
        published = values['published_ns']
        if type(published) is not int or published <= 0:
            raise ValueError('Invalid camera publication stamp')
        reason = CameraReason(values['reason'])
        lane = LaneState(values['lane']) if values['lane'] is not None else None
        stamp, frame_id = values['stamp_ns'], values['frame_id']
        if stamp is not None or frame_id:
            check_identity(stamp, frame_id)
        speed, steer = values['speed'], values['steer']
        if any(type(value) not in (int, float) or not math.isfinite(value) for value in (speed, steer)):
            raise ValueError('Invalid camera command')
        command = Command(speed, steer)
        if reason == CameraReason.TRACKING:
            if not stamp or lane not in (LaneState.BOTH, LaneState.ESTIMATED) or speed <= 0:
                raise ValueError('Unverified tracking command')
        elif command != STOPPED or (reason == CameraReason.NO_LANE and (
            not stamp or lane != LaneState.LOST
        )):
            raise ValueError('Inconsistent camera stop observation')
        return published, cls(reason, command, lane, stamp, frame_id)


class CameraAdapter:
    def __init__(self, config=CameraConfig()):
        self.config = config
        self.last_stamp = 0
        self.frame_id = None
        self.sample = None
        self.result = CameraResult(CameraReason.WAIT_FRAME)

    def update(self, frame, now, ros_now):
        if frame.stamp_ns <= self.last_stamp or not stamp_is_fresh(
            frame.stamp_ns, ros_now, self.config.lane_timeout,
        ):
            return False
        self.last_stamp = frame.stamp_ns
        self.sample = SampleTime(now, frame.stamp_ns)
        if self.frame_id is None:
            self.frame_id = frame.frame_id
        reason, command = self.classify(frame)
        self.result = CameraResult(reason, command, frame.lane, frame.stamp_ns, frame.frame_id)
        return True

    def classify(self, frame):
        if frame.frame_id != self.frame_id:
            return CameraReason.INVALID_FRAME, STOPPED
        if frame.path == 'SAFETY_STOP' or self.config.speed == 0:
            return CameraReason.SAFETY_STOP, STOPPED
        if (type(frame.speed_scale) not in (int, float)
                or not math.isfinite(frame.speed_scale) or not 0. < frame.speed_scale <= 1.):
            return CameraReason.INVALID_FRAME, STOPPED
        value = frame.normalized
        if value is not None and (
            type(value) not in (int, float) or not -1. <= value <= 1.
        ):
            return CameraReason.INVALID_STEERING, STOPPED
        if frame.path == 'INVALID_PATH' and frame.lane == LaneState.LOST and value is None:
            return CameraReason.NO_LANE, STOPPED
        if frame.path != 'VALID_PATH' or frame.lane == LaneState.LOST:
            return CameraReason.INVALID_PATH, STOPPED
        if value is None:
            return CameraReason.INVALID_STEERING, STOPPED
        # Image steering is positive to the right, Ackermann is positive to the left.
        raw_steer = -value * self.config.steering_max_rad + self.config.steer_bias_rad
        steer = max(-self.config.steering_max_rad, min(self.config.steering_max_rad, raw_steer))
        return CameraReason.TRACKING, Command(
            self.config.speed * frame.speed_scale, steer,
        )

    def invalidate(self):
        self.sample = None
        self.result = CameraResult(CameraReason.INVALID_FRAME)

    def command(self, now, ros_now):
        timeout = (self.config.following_timeout if self.result.reason == CameraReason.TRACKING
                   else self.config.lane_timeout)
        if self.sample is not None and not self.sample.fresh(now, timeout, ros_now):
            return CameraResult(CameraReason.STALE)
        return self.result
