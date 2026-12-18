#!/usr/bin/env python3
"""ROS-free, SIMULATION-ONLY V14 path-aware SAC/Gap supervisor.

Unlike v14_auto_logic.py, uses the risk along the proposed SAC steering
trajectory, not only the minimum in a fixed forward LiDAR cone. This is
an experimental safety heuristic, NOT a collision-free guarantee.
"""
from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np
from .v14_auto_logic import front_clearance
from .v14_risk_port import RiskAdapter


@dataclass(frozen=True)
class PathChoice:
    choice: str  # 'sac', 'gap', 'stop'
    reason: str
    front_m: Optional[float]
    sac_clearance_m: Optional[float]
    sac_margin_m: Optional[float]
    gap_clearance_m: Optional[float]
    gap_margin_m: Optional[float]
    sac_eligible: bool


class V14PathSelector:
    """Require persistent SAC-safe trajectory before leaving Gap mode.

    - Gap is the default and fallback controller.
    - Select SAC only if its proposed path has comfortable clearance.
    - Return to Gap immediately when SAC path margin collapses.
    - STOP for missing sensor, missing Gap (fallback), or emergency range.
    """

    def __init__(self, geometry, sac_enter_margin_m=0.60,
                 sac_exit_margin_m=0.30, sac_min_clearance_m=1.0,
                 sac_safe_hold_s=2.50, gap_min_hold_s=2.50,
                 emergency_front_m=0.40, speed_eval_cap_mps=0.50,
                 sac_reentry_cooldown_s=3.50,
                 quick_sac_threshold_s=2.0,
                 quick_sac_cooldown_s=6.0):
        cfg = (sac_enter_margin_m, sac_exit_margin_m,
               sac_min_clearance_m, sac_safe_hold_s, gap_min_hold_s,
               emergency_front_m, speed_eval_cap_mps,
               sac_reentry_cooldown_s, quick_sac_threshold_s,
               quick_sac_cooldown_s)
        if any(not math.isfinite(float(v)) for v in cfg):
            raise ValueError('Nonfinite selector parameter')
        if not (0 < emergency_front_m < sac_min_clearance_m and
                0 < sac_exit_margin_m < sac_enter_margin_m and
                sac_safe_hold_s >= 0 and gap_min_hold_s >= 0 and
                0 < speed_eval_cap_mps <= 5.0 and
                0 < sac_reentry_cooldown_s <= 20 and
                0 < quick_sac_threshold_s <= 20 and
                sac_reentry_cooldown_s <= quick_sac_cooldown_s <= 30):
            raise ValueError('Inconsistent selector parameters')
        self.enter_margin = sac_enter_margin_m
        self.exit_margin = sac_exit_margin_m
        self.min_clearance = sac_min_clearance_m
        self.safe_hold = sac_safe_hold_s
        self.gap_hold = gap_min_hold_s
        self.emergency = emergency_front_m
        self.speed_cap = speed_eval_cap_mps
        self.reentry_cooldown = float(sac_reentry_cooldown_s)
        self.quick_sac_threshold = float(quick_sac_threshold_s)
        self.quick_sac_cooldown = float(quick_sac_cooldown_s)
        self.risk = RiskAdapter(geometry)
        self.reset()

    def reset(self):
        self.mode = 'gap'
        self.gap_since = None
        self.sac_safe_since = None
        self.sac_since = None
        self.next_sac_allowed = -math.inf

    def _risk_for(self, scan, speed_mps, steer, command_speed):
        if not (math.isfinite(steer) and math.isfinite(command_speed)):
            raise ValueError('Nonfinite controller command')
        if abs(steer) > math.radians(24.0) + 1e-3 or command_speed < 0:
            raise ValueError('Controller command beyond bounds')
        # Original RiskAdapter predicts wall_steer + .10*residual. Set wall
        # steer to proposed *absolute* steering and residual to 0. This keeps
        # the original geometric collision evaluator without guessing an
        # unknown SAC residual.
        evaluation_speed = max(0.0, float(speed_mps),
                               min(float(command_speed), self.speed_cap))
        self.risk.update(scan, evaluation_speed, (float(steer), 1.0))
        return self.risk._risk(0.0)

    def select(self, now: float, scan: Optional[Sequence[float]],
               speed_mps: Optional[float], sac_cmd: Optional[tuple],
               gap_cmd: Optional[tuple], scan_fresh: bool,
               odom_fresh: bool, sac_fresh: bool, gap_fresh: bool,
               angle_min=-2.35, angle_increment=4.70 / 1079,
               range_max=30.0) -> PathChoice:
        front = None
        sr = gr = None
        def out(choice, reason, eligible=False):
            return PathChoice(
                choice, reason, front,
                None if sr is None else float(sr['clearance']),
                None if sr is None else float(sr['margin']),
                None if gr is None else float(gr['clearance']),
                None if gr is None else float(gr['margin']), bool(eligible))

        if not math.isfinite(now) or not scan_fresh or not odom_fresh or scan is None:
            self.reset()
            return out('stop', 'missing/stale scan or odometry')
        scan_arr = np.asarray(scan, dtype=np.float64).reshape(-1)
        if (scan_arr.size != 1080 or
                not math.isfinite(angle_min) or abs(angle_min + 2.35) > 0.02 or
                not math.isfinite(angle_increment) or
                abs(angle_increment * (scan_arr.size - 1) - 4.70) > 0.02):
            self.reset()
            return out('stop', 'LiDAR geometry differs from V14 training')
        if speed_mps is None or not math.isfinite(float(speed_mps)):
            self.reset()
            return out('stop', 'invalid odometry speed')
        front = front_clearance(scan_arr, angle_min, angle_increment, range_max)
        if front is None:
            self.reset()
            return out('stop', 'invalid forward LiDAR')
        if front <= self.emergency:
            self.reset()
            return out('stop', f'emergency range <= {self.emergency:.2f}m')
        if not gap_fresh or gap_cmd is None:
            self.reset()
            return out('stop', 'Gap fallback command stale/missing')
        try:
            gr = self._risk_for(scan_arr, speed_mps, *gap_cmd)
            if gr['scan_count'] < 30:
                self.reset()
                return out('stop', 'too few valid LiDAR returns')
            if sac_fresh and sac_cmd is not None:
                sr = self._risk_for(scan_arr, speed_mps, *sac_cmd)
        except (ValueError, TypeError, FloatingPointError, ZeroDivisionError):
            self.reset()
            return out('stop', 'invalid command or risk evaluation failed')

        sac_candidate = (sr is not None and sac_cmd[1] > 0.01 and
                         not sr['shield'] and
                         sr['margin'] >= self.enter_margin and
                         sr['clearance'] >= self.min_clearance)
        sac_continue = (sr is not None and sac_cmd[1] > 0.01 and
                        not sr['shield'] and sr['margin'] > self.exit_margin)
        if self.mode == 'sac':
            if not sac_continue:
                # Safety is always immediate: do NOT enforce minimum SAC hold.
                # Instead, defer the *next admission* to prevent chattering.
                active_s = max(0.0, now - self.sac_since) if self.sac_since is not None else 0.0
                cooldown = (self.quick_sac_cooldown
                            if active_s < self.quick_sac_threshold
                            else self.reentry_cooldown)
                self.next_sac_allowed = max(self.next_sac_allowed, now + cooldown)
                self.mode = 'gap'
                self.gap_since = now
                self.sac_since = None
                self.sac_safe_since = None
                return out('gap', 'SAC unsafe: immediate Gap + SAC reentry cooldown', sac_candidate)
            return out('sac', 'SAC path acceptable (exit hysteresis)', sac_candidate)

        if self.gap_since is None:
            self.gap_since = now
        # Cooldown only blocks Gap->SAC; it NEVER delays emergency STOP or SAC->Gap.
        if now < self.next_sac_allowed:
            self.sac_safe_since = None
            return out('gap', 'waiting for post-SAC cooldown', sac_candidate)
        if not sac_candidate:
            self.sac_safe_since = None
            return out('gap', 'SAC path margin/clearance insufficient', False)
        if self.sac_safe_since is None:
            self.sac_safe_since = now
        if (now - self.sac_safe_since >= self.safe_hold and
                now - self.gap_since >= self.gap_hold):
            self.mode = 'sac'
            self.sac_since = now
            self.gap_since = None
            return out('sac', 'SAC safe-path dwell satisfied', True)
        return out('gap', 'waiting for persistent safe SAC path', True)
