"""ROS 2 adapter with an isolated, hardware-disabled interlock test path."""

from collections import deque
from copy import copy
from dataclasses import asdict
import json
import math
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Bool, Header, String
from vesc_msgs.msg import VescStateStamped
from builtin_interfaces.msg import Time

from .camera_core import CameraResult
from .core import CameraReason, Command, Config, SampleTime, Selector, scan_view, stamp_is_fresh
from .ros_runtime import run_node
from .ros_topics import (
    CAMERA_OBSERVATION, CONDITIONED_SCAN, DRIVE, ESTOP, GUARDED_ESTOP, GUARDED_REFERENCE, HARDWARE_TOPICS,
    PREVIEW, fixed_publisher, resolve_inputs,
)
from .scan_clock import ScanClock


STATUS = '/switch/status'
TELEMETRY = '/sensors/core'
CONTROLLER_STATUS = '/control/status'
CONTROLLER_FAULTS = {
    'actuator_publisher_conflict', 'battery_voltage', 'control_loop_stall',
    'motor_overcurrent', 'overspeed', 'pcb_temperature', 'reverse_motion',
}
CONTROLLER_TELEMETRY_TIMEOUTS = {'telemetry_invalid_or_timeout', 'telemetry_stamp_expired'}


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class SectionSwitch(Node):
    def __init__(self, **kwargs):
        super().__init__('section_switch', **kwargs)
        config = asdict(Config())
        input_defaults = {
            'scan_topic': '/scan', 'lidar_cmd_topic': '/gap_cmd',
            'camera_observation_topic': CAMERA_OBSERVATION, 'odom_topic': '/vesc/odom',
            'estop_topic': ESTOP, 'telemetry_topic': TELEMETRY,
            'controller_status_topic': CONTROLLER_STATUS,
        }
        defaults = dict(config, **input_defaults, odom_child_frame='base_link',
                        output_topic=PREVIEW, hardware_output=False, allow_drive=False, require_controller=False,
                        scan_clock='ros', publish_conditioned_scan=False, lidar_only=False,
                        lidar_target_speed=0.0, manual_button=-1, manual_only=False,
                        manual_max_speed=1.0, lidar_policy='guarded',
                        lidar_only_preview=False, preview_zero_as_clear=False, track_zero_as_clear=False,
                        camera_track_speed=1.0, camera_gap_fallback=False)
        startup_names = {'car_front', 'car_rear', 'car_half_width', 'lidar_offset', 'wheelbase',
                         'lidar_yaw_deg', 'steering_max', 'steering_rate_deg_s', 'sensor_timeout',
                         'scan_clock', 'publish_conditioned_scan', 'lidar_only', 'lidar_only_preview',
                         'preview_zero_as_clear', 'track_zero_as_clear',
                         'lidar_target_speed', 'manual_button', 'manual_only', 'manual_max_speed', 'lidar_policy',
                         'camera_track', 'camera_track_speed', 'camera_gap_fallback'}
        startup_descriptor = ParameterDescriptor(read_only=True)
        params = {
            name: self.declare_parameter(
                name, value, startup_descriptor if name in startup_names else None,
            ).value
            for name, value in defaults.items()
        }
        if params['lidar_only_preview'] and params['output_topic'] != PREVIEW:
            raise ValueError('LiDAR-only profile requires the preview output')
        self.lidar_only = params['lidar_only']
        self.lidar_policy = params['lidar_policy']
        self.preview_zero_as_clear = params['preview_zero_as_clear']
        self.track_zero_as_clear = params['track_zero_as_clear']
        guarded_drive = params['output_topic'] == DRIVE and (
            params['camera_track'] or (self.lidar_only and self.lidar_policy == 'guarded')
        )
        if self.preview_zero_as_clear and (params['hardware_output'] or not (guarded_drive or params['camera_track'])):
            raise ValueError('preview_zero_as_clear requires a guarded LiDAR or camera track launch with hardware output off')
        if self.track_zero_as_clear and (not guarded_drive or not params['hardware_output']):
            raise ValueError('track_zero_as_clear requires guarded LiDAR or camera track hardware output')
        self.zero_as_clear = self.preview_zero_as_clear or self.track_zero_as_clear
        if self.lidar_policy not in ('guarded', 'sac_direct'):
            raise ValueError('Unknown LiDAR policy')
        direct_lidar = self.lidar_policy == 'sac_direct'
        if direct_lidar and (not self.lidar_only or params['manual_button'] < 0):
            raise ValueError('sac_direct requires lidar_only and an enabled joystick override')
        self.manual_only = params['manual_only']
        self.manual_max_speed = params['manual_max_speed']
        if self.manual_only and not direct_lidar:
            raise ValueError('manual_only requires the LiDAR SAC direct profile')
        if not .60 <= self.manual_max_speed <= 5.0:
            raise ValueError('manual_max_speed must be between 0.60 and 2.0 m/s')
        if self.lidar_only or params['lidar_only_preview']:
            params['allow_lidar_without_camera'] = True
        target_speed = params['lidar_target_speed']
        if target_speed != 0.0:
            if not self.lidar_only or not 1.0 <= target_speed <= 5.0:
                raise ValueError('lidar_target_speed requires lidar_only and a limit of 1.0–4.0 m/s')
            params['speed_max'] = target_speed
            params['reduce_lidar_speed_on_blockage'] = True
        if params['camera_track']:
            if self.lidar_only or params['lidar_only_preview'] or not .5 <= params['camera_track_speed'] <= 5.0:
                raise ValueError('camera_track requires camera input and camera_track_speed between 0.5 and 2.0 m/s')
            params['speed_max'] = params['camera_track_speed']
            params['allow_lidar_without_camera'] = True
        if self.manual_only:
            params['speed_max'] = self.manual_max_speed
        self.cfg = Config(**{name: params[name] for name in config})
        if direct_lidar and not self.manual_only and self.cfg.speed_max > 1.0:
            raise ValueError('sac_direct requires a speed cap of at most 1.0 m/s')
        self.selector = Selector(
            self.cfg,
            direct_lidar=direct_lidar,
            manual_only=self.manual_only,
            check_observed_path=(params['output_topic'] != PREVIEW or params['hardware_output']
                                 or self.preview_zero_as_clear),
            diagnose_launch_paths=params['output_topic'] == DRIVE and not params['hardware_output'],
            zero_as_clear=self.zero_as_clear,
        )
        self.scan_clock = ScanClock(params['scan_clock'], self.cfg.sensor_timeout, self.cfg.confirm_s)
        self.odom_child_frame = params['odom_child_frame']
        if not self.odom_child_frame:
            raise ValueError('odom_child_frame must be nonempty')

        output = params['output_topic']
        if output not in (DRIVE, PREVIEW):
            raise ValueError(f'output_topic must be {DRIVE} or {PREVIEW}')
        if output == DRIVE and not params['allow_drive']:
            raise ValueError('Explicit allow_drive:=true required for /drive interlock testing')
        topics = {name: params[name] for name in input_defaults}
        resolved = resolve_inputs(self, topics, {
            DRIVE, PREVIEW, STATUS, GUARDED_REFERENCE, GUARDED_ESTOP, CONDITIONED_SCAN,
        } | HARDWARE_TOPICS)
        if output == DRIVE and (
            resolved['estop_topic'] != ESTOP or resolved['telemetry_topic'] != TELEMETRY
            or resolved['controller_status_topic'] != CONTROLLER_STATUS
        ):
            raise ValueError('/drive requires the vehicle e-stop, VESC and controller status topics')

        self.pub = fixed_publisher(self, AckermannDriveStamped, output, 1)
        self.status = fixed_publisher(self, String, STATUS, 1)
        self.output_topic = self.pub.topic_name
        self.interlock_test = self.output_topic == DRIVE
        self.hardware_output = params['hardware_output']
        if self.hardware_output and not self.interlock_test:
            raise ValueError('Hardware requires guarded drive output')
        self.require_controller = params['require_controller'] or self.interlock_test
        self.guarded_reference = self.guarded_estop = None
        if self.interlock_test:
            self.guarded_reference = fixed_publisher(self, AckermannDriveStamped, GUARDED_REFERENCE, 1)
            self.guarded_estop = fixed_publisher(self, Bool, GUARDED_ESTOP, 1)
        self.last_stamps = {}
        self.odom_frame = None
        self.telemetry = None
        self.controller_status = None
        self.controller_was_active = False
        self.camera_frame_id = None
        self.camera_topic = resolved['camera_observation_topic']
        self.drive_conflict = False
        self.drive_single_since = None
        self.last_status = None

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.manual_button = params['manual_button']
        if self.manual_button < -1 or self.manual_button == 4:
            raise ValueError('manual_button must be -1 or a button index distinct from LB (4)')
        self.joy_time = None
        self.manual_mode = 'wait'
        self.manual_command = Command(0., 0.)
        if self.manual_button >= 0:
            self.create_subscription(Joy, '/joy', self.joy_cb, qos)
        self.scan_topic, self.lidar_cmd_topic = resolved['scan_topic'], resolved['lidar_cmd_topic']
        self.conditioned_scan = (
            fixed_publisher(self, LaserScan, CONDITIONED_SCAN, qos) if params['publish_conditioned_scan'] else None
        )
        self.forwarded_scans = deque(maxlen=128)
        self.scan_frame = None
        self.scan_input_reason = 'WAIT_SCAN'
        self.scan_source_stamp = None
        self.create_subscription(LaserScan, topics['scan_topic'], self.scan_cb, qos)
        if not self.manual_only:
            self.create_subscription(Odometry, topics['odom_topic'], self.odom_cb, qos)
        self.create_subscription(
            AckermannDriveStamped, topics['lidar_cmd_topic'], lambda msg: self.cmd_cb('lidar', msg), qos,
        )
        self.gap_fallback_topic = None
        if params['camera_gap_fallback']:
            gap_topic = '/gap_cmd'
            if (not self.cfg.camera_track or self.conditioned_scan is None
                    or self.resolve_topic_name(gap_topic) != gap_topic or self.lidar_cmd_topic == gap_topic):
                raise ValueError('Camera Gap fallback requires separate conditioned LiDAR planners')
            self.gap_fallback_topic = self.create_subscription(
                AckermannDriveStamped, gap_topic, lambda msg: self.cmd_cb('gap', msg), qos,
            ).topic_name
        if not self.lidar_only:
            self.create_subscription(String, topics['camera_observation_topic'], self.camera_cb, 10)
        self.create_subscription(Bool, topics['estop_topic'], self.estop_cb, 10)
        self.create_subscription(VescStateStamped, topics['telemetry_topic'], self.telemetry_cb, qos)
        self.create_subscription(String, topics['controller_status_topic'], self.controller_status_cb, qos)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        if self.interlock_test:
            self.get_logger().info('Interlock bench, private controller output and graph-only /drive')
        else:
            self.get_logger().info(f'Output {self.output_topic}, initial mode lidar')

    def accept_stamp(self, key, stamp, timeout):
        if stamp <= self.last_stamps.get(key, 0):
            return False
        if not stamp_is_fresh(stamp, self.get_clock().now().nanoseconds, timeout):
            return False
        self.last_stamps[key] = stamp
        return True

    def revoke_scan(self):
        self.selector.invalidate_scan()
        self.selector.cmd.pop('lidar', None)
        self.selector.cmd.pop('gap', None)
        self.forwarded_scans.clear()

    def scan_cb(self, msg):
        steady = time.monotonic_ns()
        self.scan_source_stamp = stamp_ns(msg)
        frame = msg.header.frame_id
        if not frame.strip() or (self.scan_frame is not None and frame != self.scan_frame):
            self.scan_input_reason = 'UNEXPECTED_SCAN_FRAME'
            self.revoke_scan()
            return
        alignment = self.scan_clock.accept(self.scan_source_stamp, self.get_clock().now().nanoseconds, steady)
        self.scan_input_reason = alignment.reason
        stamp = alignment.stamp_ns
        if stamp is None:
            if alignment.reason != 'DUPLICATE_SCAN':
                self.revoke_scan()
            return
        self.scan_frame = frame
        last_angle = msg.angle_min + max(0, len(msg.ranges) - 1) * msg.angle_increment
        ranges = msg.ranges
        if not math.isfinite(msg.angle_max) or abs(last_angle - msg.angle_max) > abs(msg.angle_increment) / 2 + 1e-6:
            ranges = ()
        view = scan_view(
            ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, self.cfg,
            zero_as_clear=self.zero_as_clear,
        )
        self.selector.on_scan(view, steady / 1e9, stamp)
        if not (view.healthy or view.partial):
            self.scan_input_reason = 'NO_VALID_RETURNS' if view.coverage is not None else 'INVALID_SCAN_GEOMETRY'
            self.selector.cmd.pop('lidar', None)
            self.selector.cmd.pop('gap', None)
            self.forwarded_scans.clear()
        elif self.conditioned_scan is not None:
            sec, nanosec = divmod(stamp, 1_000_000_000)
            conditioned = copy(msg)
            conditioned.header = Header(stamp=Time(sec=sec, nanosec=nanosec), frame_id=frame)
            if self.zero_as_clear:
                conditioned.ranges = [msg.range_max if value == 0. else value for value in msg.ranges]
            self.forwarded_scans.append(stamp)
            self.conditioned_scan.publish(conditioned)

    def camera_cb(self, msg):
        now = time.monotonic()
        try:
            published, observation = CameraResult.decode(msg.data)
        except (ValueError, TypeError, KeyError, OverflowError):
            self.selector.on_camera(CameraReason.INVALID_FRAME, None, None, now)
            return
        if not self.accept_stamp('camera_observation', published, self.cfg.sensor_timeout):
            return
        stamp = observation.stamp_ns
        if stamp is not None:
            if not self.accept_stamp('camera_frame', stamp, self.cfg.camera_command_timeout):
                return
            if self.camera_frame_id is None:
                self.camera_frame_id = observation.frame_id
            if observation.frame_id != self.camera_frame_id:
                self.selector.on_camera(CameraReason.INVALID_FRAME, None, None, now)
                return
        self.selector.on_camera(observation.reason, observation.lane, observation.command, now, stamp)

    def odom_cb(self, msg):
        stamp = stamp_ns(msg)
        if not self.accept_stamp('odom', stamp, self.cfg.odom_timeout):
            return
        frame = msg.header.frame_id
        if msg.child_frame_id != self.odom_child_frame or not frame or (
            self.odom_frame is not None and frame != self.odom_frame
        ):
            self.selector.odom_fault = True
            return
        self.odom_frame = frame
        position = msg.pose.pose.position
        self.selector.on_odom(position.x, position.y, msg.twist.twist.linear.x, time.monotonic(), stamp)

    def cmd_cb(self, mode, msg):
        now = time.monotonic()
        stamp = stamp_ns(msg)
        command = Command(msg.drive.speed, msg.drive.steering_angle)
        if not command.valid() or msg.header.frame_id != self.odom_child_frame:
            self.selector.on_cmd(mode, None, now)
            return
        if mode in ('lidar', 'gap') and self.conditioned_scan is not None and stamp not in self.forwarded_scans:
            self.selector.on_cmd(mode, None, now)
            return
        previous = self.last_stamps.get(mode, 0)
        if 0 < stamp <= previous:
            if stamp == previous and command.speed == 0:
                self.selector.on_cmd(mode, command, now, stamp)
            return
        if not self.accept_stamp(mode, stamp, self.cfg.command_timeout):
            self.selector.on_cmd(mode, None, now)
            return
        self.selector.on_cmd(mode, command, now, stamp)

    def estop_cb(self, msg):
        if msg.data:
            self.selector.estop = True

    def latch_hardware_fault(self, reason):
        if self.selector.hardware_fault is None:
            self.selector.hardware_fault = reason
            self.get_logger().error(f'Hardware fault latched: {reason}')

    def telemetry_cb(self, msg):
        stamp = stamp_ns(msg)
        if not self.accept_stamp('telemetry', stamp, self.cfg.telemetry_timeout):
            return
        self.telemetry = SampleTime(time.monotonic(), stamp)
        state = msg.state
        if state.fault_code:
            self.latch_hardware_fault(f'vesc_fault_{state.fault_code}')
        elif not all(map(math.isfinite, (state.voltage_input, state.current_motor, state.current_input, state.speed))):
            self.latch_hardware_fault('vesc_telemetry_invalid')

    def controller_status_cb(self, msg):
        try:
            values = json.loads(msg.data)
            state, issued = values['state'], values['stamp']
            if not isinstance(state, str) or type(issued) not in (int, float):
                return
            issued_ns = int(float(issued) * 1e9)
        except (ValueError, KeyError, TypeError, OverflowError):
            return
        if not self.accept_stamp('controller', issued_ns, self.cfg.telemetry_timeout):
            return
        if state == 'estop':
            self.selector.estop = True
        elif state in CONTROLLER_FAULTS or state.startswith('vesc_fault_'):
            self.latch_hardware_fault(state)
        elif state in CONTROLLER_TELEMETRY_TIMEOUTS and self.controller_was_active:
            self.latch_hardware_fault(state)
        active = values.get('active') is True and state == 'active'
        angle = values.get('steering')
        if type(angle) not in (int, float) or not -self.cfg.steering_max <= angle <= self.cfg.steering_max:
            angle = None
        if self.require_controller and values.get('output_enabled') is not self.hardware_output:
            self.latch_hardware_fault('controller_hardware_output_present')
        ready = active and angle is not None and values.get('output_enabled') is self.hardware_output
        self.controller_status = (SampleTime(time.monotonic(), issued_ns), ready, angle)
        input_error = values.get('input_error')
        intentional_release = (
            state == 'disabled'
            and values.get('enable_requested') is False
            and input_error is None
        )
        if intentional_release:
            self.controller_was_active = False
        elif self.require_controller and self.controller_was_active:
            if state == 'enable_timeout':
                self.latch_hardware_fault('controller_deactivated:enable_timeout')
            elif state == 'disabled' and isinstance(input_error, str) and (
                    input_error == 'estop' or input_error in CONTROLLER_FAULTS
                    or input_error in CONTROLLER_TELEMETRY_TIMEOUTS or input_error.startswith('vesc_fault_')):
                self.latch_hardware_fault(input_error)
        self.controller_was_active |= ready

    def command_message(self, speed, steer):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_child_frame
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steer)
        return msg

    def publish(self, speed, steer):
        self.pub.publish(self.command_message(speed, steer))

    def drive_graph_ready(self, now):
        count = self.count_publishers(self.output_topic)
        if count != 1:
            if count > 1:
                self.drive_conflict = True
            self.drive_single_since = None
            return False
        if self.drive_single_since is None:
            self.drive_single_since = now
        return now - self.drive_single_since >= self.cfg.confirm_s

    def controller_ready(self, now, ros_now):
        sample = self.controller_status
        if sample is None or not sample[0].fresh(now, self.cfg.telemetry_timeout, ros_now):
            if self.require_controller and self.controller_was_active:
                self.latch_hardware_fault('controller_status_timeout')
            return not self.require_controller, None
        received, ready, angle = sample
        if ready:
            age = max(now - received.received, (ros_now - received.stamp_ns) / 1e9)
            steering = angle, self.cfg.controller_steer_rate * age
            return True, steering
        return not self.require_controller, None

    def guarded_controller_link(self):
        publishers = self.get_publishers_info_by_topic(CONTROLLER_STATUS)
        if len(publishers) != 1:
            return False
        status_owner = (publishers[0].node_namespace, publishers[0].node_name)
        for topic in (GUARDED_REFERENCE, GUARDED_ESTOP):
            subscribers = self.get_subscriptions_info_by_topic(topic)
            owners = [(info.node_namespace, info.node_name) for info in subscribers]
            if owners != [status_owner]:
                return False
        if any((info.node_namespace, info.node_name) == status_owner
               for info in self.get_subscriptions_info_by_topic(DRIVE)):
            self.latch_hardware_fault('controller_subscribes_public_drive')
            return False
        return True

    def joy_cb(self, msg):
        now = time.monotonic()
        if self.joy_time is None or now - self.joy_time > .25:
            self.manual_mode = 'wait'
        self.joy_time = now
        self.manual_command = Command(0., 0.)
        if len(msg.buttons) <= max(4, self.manual_button) or len(msg.axes) <= 4:
            self.manual_mode = 'wait'
            return
        steer, throttle = msg.axes[0], msg.axes[4]
        alternate = msg.axes[3]
        hat = msg.axes[6] if len(msg.axes) > 6 else 0.
        if not all(math.isfinite(value) and abs(value) <= 1. for value in (steer, throttle, alternate, hat)):
            self.manual_mode = 'wait'
        elif msg.buttons[self.manual_button]:
            self.manual_mode = 'manual'
        elif msg.buttons[4]:
            self.manual_mode = 'auto'
        else:
            self.manual_mode = 'ready'
        if self.manual_mode == 'manual':
            travel = max(0., throttle - .1) / .9
            if abs(alternate) > max(.15, abs(steer)):
                steer = alternate
            if abs(hat) > .5:
                steer = hat
            steering = self.cfg.steering_max * steer
            limit = min(self.manual_max_speed, self.cfg.speed_max)
            onset = min(.40, limit)
            speed = onset + (limit - onset) * travel if travel > 0. else 0.
            self.manual_command = Command(speed, steering)

    def joystick_override(self, now):
        if self.manual_button < 0:
            return None
        if self.joy_time is None or now - self.joy_time > .25:
            return Command(0., 0.)
        return None if self.manual_mode == 'auto' and not self.manual_only else self.manual_command

    def publish_interlock(self, result):
        selector = self.selector
        latched = bool(self.drive_conflict or selector.estop or selector.camera_safety_stop
                       or selector.hardware_fault or selector.odom_fault)
        self.guarded_estop.publish(Bool(data=latched))
        self.guarded_reference.publish(self.command_message(0. if latched else result.speed, result.steer))

    def tick(self):
        now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds
        live = self.interlock_test
        manual = self.joystick_override(now)
        telemetry_ready = self.telemetry is not None and self.telemetry.fresh(
            now, self.cfg.telemetry_timeout, ros_now,
        )
        if live and not telemetry_ready:
            if self.controller_was_active:
                self.latch_hardware_fault('vesc_telemetry_timeout')
            elif self.manual_button >= 0:
                self.manual_mode = 'wait'
        if not self.lidar_only and self.count_publishers(self.camera_topic) > 1:
            self.latch_hardware_fault('camera_observation_publisher_conflict')
        if self.require_controller and self.count_publishers(CONTROLLER_STATUS) > 1:
            self.latch_hardware_fault('controller_status_publisher_conflict')
        if live and any(self.count_publishers(topic) > 1 for topic in (GUARDED_REFERENCE, GUARDED_ESTOP)):
            self.latch_hardware_fault('private_interlock_publisher_conflict')
        lidar_topics = (self.scan_topic, self.lidar_cmd_topic)
        if self.gap_fallback_topic is not None:
            lidar_topics += (self.gap_fallback_topic,)
        if self.conditioned_scan is not None:
            lidar_topics += (CONDITIONED_SCAN,)
        lidar_conflict = any(self.count_publishers(topic) > 1 for topic in lidar_topics)
        if lidar_conflict:
            self.revoke_scan()
        ready, steering = self.controller_ready(now, ros_now)
        if live:
            ready = ready and self.guarded_controller_link()

        drive_ready = not live or self.drive_graph_ready(now)
        if self.drive_conflict:
            result = self.selector.output('DRIVE_PUBLISHER_CONFLICT')
        elif not drive_ready:
            result = self.selector.interrupt('WAIT_DRIVE_GRAPH', self.selector.total)
        else:
            result = self.selector.tick(now, ros_now, telemetry_ready or not live, ready, steering, manual=manual)
            if self.selector.launch_path_checks:
                self.get_logger().info('Launch path checks ' + json.dumps(self.selector.launch_path_checks))
        if not live:
            self.publish(result.speed, result.steer)
        if live:
            self.publish_interlock(result)

        selector = self.selector
        scan = selector.scan
        status = {
            'state': result.state, 'mode': result.mode, 'speed': result.speed, 'lidar_only': self.lidar_only,
            'lidar_policy': self.lidar_policy,
            'preview_zero_as_clear': self.preview_zero_as_clear,
            'track_zero_as_clear': self.track_zero_as_clear,
            'manual_only': self.manual_only,
            'steering_deg': math.degrees(result.steer), 'recovery_distance': result.distance,
            'lane_raw': selector.lane.raw, 'lane_confirmed': selector.lane.stable,
            'lane_time_basis': 'source_image_stamp_and_receipt',
            'camera_reason': selector.camera_reason, 'controller_ready': ready,
            'estimated_steering_deg': math.degrees(selector.estimated_steer),
            'walls_raw': selector.wall.raw, 'walls_confirmed': selector.wall.stable,
            'scan_time_basis': self.scan_clock.mode,
            'scan_input_reason': 'LIDAR_PUBLISHER_CONFLICT' if lidar_conflict else self.scan_input_reason,
            'scan_source_stamp_ns': self.scan_source_stamp,
            'last_aligned_scan_stamp_ns': self.scan_clock.last_output,
            'scan_sector_coverage': dict(zip(('left', 'right', 'front'), scan.sector_coverage)) if scan else {},
            'scan_zero_beams': scan.zero_beams if scan else None,
            'scan_total_beams': len(scan.coverage.angles) if scan and scan.coverage else None,
            'scan_raw_valid_beams': scan.raw_valid_beams if scan and scan.coverage else None,
            'scan_bridged_beams': scan.bridged_beams if scan and scan.coverage else None,
            'scan_perception_state': ('FULL' if scan.healthy else 'PARTIAL' if scan.partial else 'INVALID')
            if scan else 'NO_SCAN',
            'estop': selector.estop, 'odom_fault': selector.odom_fault,
            'hardware_fault': selector.hardware_fault, 'telemetry_ready': telemetry_ready,
            'telemetry_header_age_s': ((ros_now - self.telemetry.stamp_ns) / 1e9
                                       if self.telemetry is not None else None),
            'telemetry_receipt_age_s': (now - self.telemetry.received
                                        if self.telemetry is not None else None),
            'output_topic': self.output_topic, 'output_publishing': not live,
            'interlock_test': live, 'public_reference_speed': 0. if live else result.speed,
        }
        if self.manual_button >= 0:
            status['command_source'] = ('auto' if manual is None else
                                        'manual' if manual.speed > 0 else 'manual_wait')
        if self.drive_conflict:
            status['drive_publishers'] = [
                f'{info.node_namespace.rstrip("/")}/{info.node_name}'
                for info in self.get_publishers_info_by_topic(self.output_topic)
            ]
        self.status.publish(String(data=json.dumps(status, allow_nan=False)))
        key = result.state, result.mode
        if key != self.last_status:
            self.get_logger().info(f'{result.state} mode={result.mode} speed={result.speed:.2f}')
            self.last_status = key

    def stop(self):
        if not self.interlock_test:
            self.publish(0., self.selector.last_steer)
        if self.interlock_test:
            self.guarded_estop.publish(Bool(data=True))
            self.guarded_reference.publish(self.command_message(0., self.selector.last_steer))


def main(args=None):
    run_node(SectionSwitch, args, SectionSwitch.stop)
