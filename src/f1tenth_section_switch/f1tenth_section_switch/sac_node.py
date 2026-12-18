"""V14 residual policy and path selector on each conditioned vehicle scan."""
import json
import math
from pathlib import Path
import time

import numpy as np
from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .core import DIRECT_SAC_FORWARD_COVERAGE_MIN
from .ros_runtime import run_node
from .ros_topics import CONDITIONED_SCAN
from .v14.v14_path_gate_logic_v03 import V14PathSelector
from .v14.v14_ros2_core import V14ROS2Core


DEFAULT_SPEED_LIMIT = .30


class Hybrid(Node):
    def __init__(self):
        super().__init__('sac_hybrid')
        model = self.declare_parameter('model', 'robust').value
        if model not in ('robust', 'stage11', 'manual10'):
            raise ValueError('Unknown V14 model')
        directory = Path(get_package_share_directory('f1tenth_section_switch'))
        with np.load(directory / 'models' / (model + '.npz')) as data:
            self.weights = dict(data)
        self.model = model
        self.direct_policy = self.declare_parameter('direct_policy', False).value
        self.speed_limit = self.declare_parameter('speed_limit', DEFAULT_SPEED_LIMIT).value
        if not math.isfinite(self.speed_limit) or not 0.0 < self.speed_limit <= 5.0:
            raise ValueError('speed_limit must be in (0, 4] m/s')
        if self.direct_policy and self.speed_limit > 1.0:
            raise ValueError('Direct SAC speed_limit must be at most 1.0 m/s')
        # Keep the V14 training geometry for the risk model.
        geometry = dict(v_max=20., lf=.15875, lr=.17145, width=.31, length=.58)
        self.core = V14ROS2Core(geometry)
        gap = self.core.gap
        gap.recover_steering = not self.direct_policy
        for name in ('car_front', 'car_rear', 'car_half_width', 'wheelbase', 'lidar_offset'):
            value = self.declare_parameter(name, getattr(gap, name)).value
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
            setattr(gap, name, value)
        hold = self.declare_parameter('sac_admission_hold', 2.50).value
        emergency_front = self.declare_parameter('emergency_front_m', 0.36).value
        self.selector = V14PathSelector(
            geometry, speed_eval_cap_mps=max(.50, self.speed_limit),
            sac_safe_hold_s=hold, gap_min_hold_s=hold,
            emergency_front_m=emergency_front,
        )
        self.odom = None
        self.odom_invalid_reason = 'no_odometry'
        self.yaw = 0.
        self.previous = None
        self.selected = (0., 0.)
        self.create_subscription(String, '/switch/status', self.selected_command, 1)
        self.pub = self.create_publisher(AckermannDriveStamped, '/switch/hybrid_cmd', 1)
        self.status = self.create_publisher(String, '/switch/hybrid_status', 10)
        latest_sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, self.declare_parameter('odom_topic', '/vesc/odom').value,
                                 self.odometry, latest_sensor)
        self.create_subscription(LaserScan, CONDITIONED_SCAN, self.scan, latest_sensor)

    def selected_command(self, msg):
        try:
            status = json.loads(msg.data)
            steer = math.radians(float(status['steering_deg']))
            speed = float(status['speed'])
            if math.isfinite(speed) and math.isfinite(steer):
                self.selected = speed, steer
        except (ValueError, TypeError, KeyError):
            pass

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def odometry(self, msg):
        stamp = self.stamp(msg)
        speed, omega = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        if not all(map(math.isfinite, (speed, omega))):
            self.odom = None
            self.odom_invalid_reason = 'nonfinite_odometry'
            return
        self.odom_invalid_reason = None
        if self.odom and 0 < stamp - self.odom[0] < .2:
            self.yaw += omega * (stamp - self.odom[0])
        self.odom = stamp, max(0., speed)

    def scan(self, msg):
        callback_start = time.perf_counter()
        stamp = self.stamp(msg)
        cmd = AckermannDriveStamped()
        cmd.header = msg.header
        cmd.header.frame_id = 'base_link'
        info = dict(model=self.model, model_sha256=str(self.weights['sha256']), stamp=stamp,
                    speed_limit=self.speed_limit)
        try:
            now = self.get_clock().now().nanoseconds * 1e-9
            scan_age = now - stamp
            odom_age = now - self.odom[0] if self.odom is not None else None
            info.update(scan_age_s=scan_age, odom_age_s=odom_age,
                        odom_invalid_reason=self.odom_invalid_reason)
            if odom_age is None or not 0 <= odom_age <= .2 or not 0 <= scan_age <= .25:
                raise ValueError('stale_sensor')
            if self.previous is not None and stamp <= self.previous:
                raise ValueError('scan_order')
            if self.previous is None or stamp-self.previous > .25:
                self.core.reset(self.odom[1])
                self.selector.reset()
            self.previous = stamp
            if not math.isfinite(msg.angle_increment) or msg.angle_increment == 0:
                raise ValueError('scan_increment')
            indices = np.rint((np.linspace(-2.35, 2.35, 1080)-msg.angle_min)/msg.angle_increment).astype(int)
            if indices.min() < 0 or indices.max() >= len(msg.ranges):
                raise ValueError('scan_fov')
            scan = np.asarray(msg.ranges)[indices]
            valid = np.isfinite(scan) & (scan >= max(.01,msg.range_min)) & (scan <= msg.range_max)
            fraction = float(valid.mean())
            forward_fraction = float(valid[520:560].mean())
            info.update(valid_beam_fraction=fraction, valid_beams=int(valid.sum()),
                        total_beams=len(valid), forward_valid_fraction=forward_fraction)
            if self.direct_policy:
                # The drive selector independently gates forward coverage and checks collision.
                if forward_fraction < DIRECT_SAC_FORWARD_COVERAGE_MIN:
                    raise ValueError('scan_forward_coverage')
            elif fraction < .65 and not valid[505:576].all():
                raise ValueError('scan_coverage')
            scan = np.where(valid, np.minimum(scan, 30.), .01)
            self.core.last_target, self.core.last_steer = self.selected
            observation = self.core.observe(scan, self.odom[1], self.yaw, stamp).astype(np.float32)
            x = observation
            for layer in ('latent_pi.0', 'latent_pi.2', 'mu'):
                x = self.weights[layer+'.weight'] @ x + self.weights[layer+'.bias']
                x = np.tanh(x) if layer == 'mu' else np.maximum(x, 0)
            if not np.isfinite(x).all():
                raise ValueError('invalid_actor_output')
            decoded = self.core.decode_action(
                x, commit=False, speed_scale=self.speed_limit / DEFAULT_SPEED_LIMIT,
                v11_shield=not self.direct_policy, stop_on_wall_failure=not self.direct_policy,
            )
            # Apply gentle centering bias only on straights (not during corner turns, to avoid over-steering into inner wall)
            raw_sac_steer = decoded['steer_rad']
            if abs(raw_sac_steer) < 0.12:
                l_mid = scan[620:820][valid[620:820]]
                r_mid = scan[260:460][valid[260:460]]
                left_clr = float(np.median(np.minimum(l_mid, 2.5))) if len(l_mid) >= 5 else 2.5
                right_clr = float(np.median(np.minimum(r_mid, 2.5))) if len(r_mid) >= 5 else 2.5
                center_bias = float(np.clip(0.05 * (left_clr - right_clr), -0.05, 0.05))
            else:
                center_bias = 0.0
            # Pure-side wall repulsion only (60..98 deg, valid beams only, 0.25 m)
            left_slice = scan[780:932][valid[780:932]]
            right_slice = scan[148:300][valid[148:300]]
            left_near = float(np.percentile(left_slice, 10)) if len(left_slice) >= 5 else 2.5
            right_near = float(np.percentile(right_slice, 10)) if len(right_slice) >= 5 else 2.5
            wall_repulse = 0.0
            repulse_thresh = 0.22
            if left_near < repulse_thresh:
                wall_repulse -= min(0.08, 0.8 * (repulse_thresh - left_near))
            if right_near < repulse_thresh:
                wall_repulse += min(0.08, 0.8 * (repulse_thresh - right_near))
            sac_steer = float(np.clip(decoded['steer_rad'] + center_bias + wall_repulse, -0.418, 0.418))
            sac = (sac_steer, min(decoded['v4_applied_target_mps'], 3.5))
            raw_gap = self.core.gap_cmd
            gap_steer = float(np.clip(raw_gap[0] + wall_repulse, -0.418, 0.418)) if raw_gap[1] > 0.0 else raw_gap[0]
            gap = (gap_steer, raw_gap[1])
            if self.speed_limit != DEFAULT_SPEED_LIMIT:
                # Evaluate the same capped candidates that can reach the vehicle.
                sac = (sac[0], min(sac[1], self.speed_limit))
                gap = (gap[0], min(gap[1], self.speed_limit))
            decision = self.selector.select(stamp, scan, self.odom[1], sac, gap, True, True, True, True)
            choice, reason = decision.choice, decision.reason
            if self.direct_policy:
                choice, reason = ('sac', 'direct SAC') if sac[1] > 0. else ('stop', 'direct SAC stop')
            steer, speed = {'sac': sac, 'gap': gap, 'stop': (0., 0.)}[choice]
            cmd.drive.speed = float(np.clip(speed, 0, self.speed_limit))
            cmd.drive.steering_angle = float(np.clip(steer, -.45, .45))
            self.core.policy_steps += 1
            info.update(
                choice=choice, reason=reason, sac=list(map(float, sac)),
                gap=list(map(float, gap)), observation=observation.tolist(),
                actor_action=x.tolist(), measured_speed_mps=self.odom[1],
                front_m=decision.front_m, sac_clearance_m=decision.sac_clearance_m,
                sac_margin_m=decision.sac_margin_m, gap_clearance_m=decision.gap_clearance_m,
                gap_margin_m=decision.gap_margin_m, sac_eligible=decision.sac_eligible,
                actor_shielded=decoded['v11_shield'],
                actor_path_margin_m=decoded['risk_margin_m'],
                actor_path_clearance_m=decoded['risk_clearance_m'],
            )
        except (ValueError, ArithmeticError, IndexError) as err:
            self.previous = None
            info.update(choice='stop', reason=str(err))
        info.update(callback_ms=(time.perf_counter() - callback_start) * 1000.,
                    command_age_s=self.get_clock().now().nanoseconds * 1e-9 - stamp)
        self.pub.publish(cmd)
        self.status.publish(String(data=json.dumps(dict(info, speed=cmd.drive.speed))))


def main(args=None):
    run_node(Hybrid, args)
