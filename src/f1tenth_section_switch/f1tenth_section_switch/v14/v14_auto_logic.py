#!/usr/bin/env python3
"""Conservative, ROS-independent V14 SAC / Gap selection logic.

This is an AUDIT ONLY policy-choice prototype, not collision avoidance
certification or an actuator controller. No ROS2 dependency and no publishing.
"""
from dataclasses import dataclass
import math
from typing import Optional, Sequence


@dataclass(frozen=True)
class Decision:
    choice: str  # 'sac', 'gap', or 'stop'
    reason: str
    front_m: Optional[float]


def front_clearance(ranges: Sequence[float], angle_min: float,
                    angle_increment: float, range_max: float,
                    half_cone: float = 0.38) -> Optional[float]:
    """Minimum forward valid return; +inf is treated as clear-to-range_max.

    Returns None if the scan's center cone has no meaningful measurements.
    A close single return triggers the more conservative controller.
    """
    if (not math.isfinite(angle_min) or not math.isfinite(angle_increment)
            or angle_increment <= 0.0 or not math.isfinite(range_max)
            or range_max <= 0.0):
        return None
    selected = []
    for i, raw in enumerate(ranges):
        angle = angle_min + i * angle_increment
        if abs(angle) > half_cone:
            continue
        try:
            value = float(raw)
        except (ValueError, TypeError):
            continue
        if math.isinf(value) and value > 0.0:
            selected.append(range_max)
        elif math.isfinite(value) and value > 0.05:
            selected.append(min(value, range_max))
    if not selected:
        return None
    return float(min(selected))


class AutoDecisionLogic:
    """Hysteresis, hold time, stale-input stop, hard-front stop.

    The selector only proposes a controller. It does not arbitrate /drive.
    Gap Follow can be selected near walls, not just distinct obstacles;
    therefore switching thresholds require testing on actual map geometry.
    """
    def __init__(self, enter_gap_m=1.50, exit_gap_m=2.20,
                 gap_hold_s=1.5, emergency_m=0.40):
        vals = (enter_gap_m, exit_gap_m, gap_hold_s, emergency_m)
        if not all(math.isfinite(x) for x in vals):
            raise ValueError('Nonfinite parameters')
        if not (0 < emergency_m < enter_gap_m < exit_gap_m):
            raise ValueError('Require emergency < enter_gap < exit_gap')
        if gap_hold_s < 0:
            raise ValueError('gap_hold_s must be nonnegative')
        self.enter = enter_gap_m
        self.exit = exit_gap_m
        self.hold = gap_hold_s
        self.emergency = emergency_m
        self.mode = 'sac'
        self.gap_since = None

    def select(self, now: float, front_m: Optional[float],
               scan_fresh: bool, sac_fresh: bool, gap_fresh: bool) -> Decision:
        if not math.isfinite(now):
            return Decision('stop', 'bad clock', front_m)
        if not scan_fresh or front_m is None or not math.isfinite(front_m):
            return Decision('stop', 'missing or stale LiDAR', front_m)
        if front_m <= self.emergency:
            self.mode = 'gap'
            if self.gap_since is None:
                self.gap_since = now
            return Decision('stop', 'emergency close front; do not bypass stop', front_m)
        if self.mode == 'sac' and front_m <= self.enter:
            self.mode = 'gap'
            self.gap_since = now
        elif self.mode == 'gap' and front_m >= self.exit:
            if self.gap_since is not None and now - self.gap_since >= self.hold:
                self.mode = 'sac'
                self.gap_since = None
        if self.mode == 'gap':
            if not gap_fresh:
                return Decision('stop', 'gap command missing/stale', front_m)
            return Decision('gap', 'forward proximity / gap hysteresis', front_m)
        if not sac_fresh:
            return Decision('stop', 'sac command missing/stale', front_m)
        return Decision('sac', 'forward clear / sac allowed', front_m)
