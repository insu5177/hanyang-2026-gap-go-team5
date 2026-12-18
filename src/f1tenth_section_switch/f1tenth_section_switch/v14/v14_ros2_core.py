"""V14 ROS2 sensor adapter, no ROS API and never publishes vehicle commands.

Matches original V4 (45D) -> V12 (46D) -> V11b (49D) observation pipeline.
Risk methods are copied without AST changes from the uploaded V11b source.
This is a simulation-only preview; it is NOT validated real-car control.
"""
import math
import numpy as np

from .wall_controller import WallController
from .gap_controller import GapController
from .rl_observation import make_observation
from .v14_risk_port import RiskAdapter

MAX_STEER = math.radians(24.0)
LIDAR_ANGLE_MIN = -2.35
LIDAR_ANGLE_SPAN = 4.70


class V14ROS2Core:
    def __init__(self, geometry):
        self.geometry = dict(geometry)
        required = ('v_max', 'lf', 'lr', 'width', 'length')
        missing = [k for k in required if k not in self.geometry]
        if missing:
            raise ValueError(f'Missing original F110 simulator params: {missing}')
        self.vmax = float(self.geometry['v_max'])
        if self.vmax <= 0 or not math.isfinite(self.vmax):
            raise ValueError('Bad F110 v_max')
        self.wall = WallController()
        self.gap = GapController()
        self.risk = RiskAdapter(self.geometry)
        self.reset()

    def reset(self, initial_speed=0.0):
        self.wall.reset()
        self.gap.reset()
        self.last_steer = 0.0
        self.last_target = float(np.clip(initial_speed, 0.0, self.vmax))
        self.wall_cmd = (0.0, 0.0)
        self.gap_cmd = (0.0, 0.0)
        self.last_scan = None
        self.last_speed = float(initial_speed)
        self.last_risk = None
        self.last_obs = None
        self.policy_steps = 0

    def observe(self, scan, speed, yaw_integrated, t):
        """Rebuild exact policy input for the current *sensed* robot state.

        Wall/GAP are recalculated once per 0.05s policy step. In the original
        V4 the yaw is integrated from angular velocity during physics steps.
        """
        scan = np.asarray(scan, dtype=np.float64).reshape(-1)
        if len(scan) != 1080:
            raise ValueError(f'Expected 1080 F110 LiDAR beams; got {len(scan)}')
        if not (np.isfinite(speed) and np.isfinite(yaw_integrated) and np.isfinite(t)):
            raise ValueError('Nonfinite speed, yaw or time')
        if not np.isfinite(scan).any():
            raise ValueError('No finite LiDAR measurements')

        incr = LIDAR_ANGLE_SPAN / (len(scan) - 1)  # V4 uses len-1
        self.wall_cmd = self.wall.step(
            scan, LIDAR_ANGLE_MIN, incr, 0.01, 30.0,
            float(yaw_integrated), float(t))
        self.gap_cmd = self.gap.step(
            scan, LIDAR_ANGLE_MIN, incr, 0.01, 30.0)
        obs45 = make_observation(
            scan=scan,
            measured_speed=float(speed),
            last_steer=self.last_steer,
            wall_cmd=self.wall_cmd,
            gap_cmd=self.gap_cmd,
            pure_pursuit_cmd=None,
            localized=False)
        prev_target = float(np.clip(2.0 * self.last_target / self.vmax - 1.0,
                                    -1.0, 1.0))
        obs46 = np.r_[obs45, np.float32(prev_target)]

        self.risk.update(scan, speed, self.wall_cmd)
        neutral_risk = self.risk._risk()  # V11b _observation uses neutral steer=0
        risk_features = np.asarray([
            np.clip(neutral_risk['clearance'] / neutral_risk['horizon'], 0.0, 1.0),
            np.clip(neutral_risk['ttc'] / 5.0, 0.0, 1.0),
            np.clip(neutral_risk['margin'] / 10.0, -1.0, 1.0),
        ], dtype=np.float32)
        obs49 = np.r_[obs46, risk_features].astype(np.float32)
        if obs49.shape != (49,) or not np.isfinite(obs49).all():
            raise ValueError(f'Invalid V14 observation: {obs49.shape}')
        if (obs49 < -1.000001).any() or (obs49 > 1.000001).any():
            raise ValueError('V14 observation outside [-1,1]')
        self.last_scan = scan
        self.last_speed = float(speed)
        self.last_obs = obs49
        self.last_risk = neutral_risk
        return obs49

    def decode_action(self, action, v11_shield=True, commit=True, *, speed_scale=1.0, stop_on_wall_failure=True):
        """Use original V11b -> V12 -> V4 control mapping, simulation preview.

        v11_shield=False matches the *audit* setup; v11_shield=True matches
        default V11b wrapper behavior. Neither guarantees physical safety.
        """
        if self.last_scan is None:
            raise RuntimeError('Call observe before decode_action')
        if not math.isfinite(speed_scale) or speed_scale <= 0.0:
            raise ValueError('Invalid SAC speed scale')
        raw = np.asarray(action, dtype=np.float64).reshape(2)
        if not np.isfinite(raw).all():
            raise ValueError('Invalid SAC output')
        raw = np.clip(raw, -1.0, 1.0)
        path_risk = self.risk._risk(float(raw[0]))
        effective = raw.copy()
        if v11_shield and path_risk['shield']:
            effective[1] = -1.0

        # V12 speed square law. V4 then receives 2*target/vmax-1,
        # so its linear mapping gives exactly the V12 target.
        target = self.vmax * (0.5 * (float(effective[1]) + 1.0))**2
        steer = float(np.clip(self.wall_cmd[0] + 0.10 * float(effective[0]),
                              -MAX_STEER, MAX_STEER))
        # V12 disables V4 curvature speed envelope; keep wall hard stops.
        if stop_on_wall_failure and (self.wall_cmd[1] <= 0.0 or self.wall.turn_failed):
            applied_speed = 0.0
        else:
            # Scale the runtime speed before applying obstacle-related limits.
            applied_speed = float(target * speed_scale)

        center = len(self.last_scan) // 2
        front = self.last_scan[max(0, center - 35):min(len(self.last_scan), center + 36)]
        good = front[np.isfinite(front) & (front > 0.05)]
        if good.size:
            nearest = float(good.min())
            if nearest < 0.40:
                applied_speed = 0.0
            elif nearest < 0.80:
                applied_speed = min(applied_speed, 0.50)

        if commit:
            # Internal *hypothetical* state if SAC were driving. In preview mode
            # this is not identical to closed-loop execution: commands are NOT sent.
            self.last_target = float(target)
            self.last_steer = float(steer)
            self.policy_steps += 1

        return {
            'steer_rad': steer,
            'target_speed_mps': float(target),
            'v4_applied_target_mps': float(applied_speed),
            'v11_shield': bool(path_risk['shield']),
            'risk_margin_m': float(path_risk['margin']),
            'risk_clearance_m': float(path_risk['clearance']),
            'action_steer': float(raw[0]),
            'action_speed': float(raw[1]),
            'wall_steer_rad': float(self.wall_cmd[0]),
            'gap_steer_rad': float(self.gap_cmd[0]),
        }
