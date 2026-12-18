"""ROS2 Humble adapter. Exclusive actuator ownership must be arranged upstream."""
import json
import math
import time
from dataclasses import fields

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, String
from vesc_msgs.msg import VescStateStamped

from .control import EnableGate, Gains, SpeedController, clip


class CurrentNode(Node):
    def __init__(self):
        super().__init__('current_controller')
        defaults = dict(
            assist_within_drive_limit=False, output_enabled=False, calibration_confirmed=False, rate=50.0,
            reference_topic='/drive', odom_topic='/vesc/odom',
            telemetry_topic='/sensors/core', enable_topic='/control/enable',
            estop_topic='/control/estop', current_topic='/commands/motor/current',
            brake_topic='/commands/motor/brake', servo_topic='/commands/servo/position',
            speed_topic='/commands/motor/speed', duty_topic='/commands/motor/duty_cycle',
            position_topic='/commands/motor/position',
            reference_timeout=0.25, odom_timeout=0.20, telemetry_timeout=0.30,
            enable_timeout=0.25, reference_recovery_grace=0.0, max_loop_dt=0.10, future_tolerance=0.05,
            speed_hard_limit=1.3, reverse_tolerance=0.12,
            voltage_min=9.6, voltage_max=12.7, pcb_temp_max=65.0,
            temperature_field='auto', motor_current_hard_limit=6.0, fault_brake=1.0, fault_brake_seconds=1.0,
            motor_direction=1.0, servo_gain=-1.0, servo_offset=0.5,
            servo_min=0.15, servo_max=0.85, odom_child_frame='base_link',
        )
        defaults.update(vars(Gains()))
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        if self.p['assist_within_drive_limit'] and not self.p['startup_current']:
            self.p['startup_current'] = self.p['drive_max']
        self.g = Gains(**{f.name: self.p[f.name] for f in fields(Gains)})
        self.validate()
        self.controller = SpeedController(self.g)
        self.gate = EnableGate(self.p['enable_timeout'], self.p['reference_recovery_grace'])
        self.reference = None
        self.odom = None
        self.telemetry = None
        self.estop = False
        self.was_active = False
        self.stop_until = None
        self.release_sent = True
        self.previous_tick = time.monotonic()
        self.graph_checked = -math.inf
        self.publisher_conflict = False
        self.sequence = 0
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST)
        self.reference_subscription = self.create_subscription(
            AckermannDriveStamped, self.p['reference_topic'], self.reference_cb, sensor_qos,
        )
        self.create_subscription(Odometry, self.p['odom_topic'], self.odom_cb, sensor_qos)
        self.create_subscription(VescStateStamped, self.p['telemetry_topic'], self.telemetry_cb, sensor_qos)
        self.create_subscription(Bool, self.p['enable_topic'], self.enable_cb, 1)
        self.create_subscription(Bool, self.p['estop_topic'], self.estop_cb, 1)
        prefix = '' if self.p['output_enabled'] else '/control/preview'
        self.current_pub = self.create_publisher(Float64, prefix+self.p['current_topic'], 1)
        self.brake_pub = self.create_publisher(Float64, prefix+self.p['brake_topic'], 1)
        self.servo_pub = self.create_publisher(Float64, prefix+self.p['servo_topic'], 1)
        self.diag_pub = self.create_publisher(String, '/control/status', 1)
        self.create_timer(1.0/self.p['rate'], self.tick)
        self.get_logger().info('Hardware output ON' if self.p['output_enabled'] else 'PREVIEW ONLY: hardware output OFF')
        self.get_logger().info('Startup parameters are fixed. Stop and relaunch after YAML edits.')

    def validate(self):
        p = self.p
        if p['output_enabled'] and not p['calibration_confirmed']:
            raise ValueError('Set calibration_confirmed only after completing README hardware checks')
        for value in p.values():
            if isinstance(value, (float, int)) and not math.isfinite(value):
                raise ValueError('Non-finite parameter')
        for key in ('rate', 'reference_timeout', 'odom_timeout', 'telemetry_timeout',
                    'enable_timeout', 'max_loop_dt', 'speed_hard_limit', 'fault_brake_seconds',
                    'pcb_temp_max', 'motor_current_hard_limit'):
            if p[key] <= 0:
                raise ValueError(f'{key} must be positive')
        if self.g.startup_current and self.g.startup_current >= p['motor_current_hard_limit']:
            raise ValueError('Startup current must stay below the measured motor current trip threshold')
        if p['motor_direction'] not in (-1.0, 1.0) or p['servo_gain'] == 0:
            raise ValueError('Check motor direction and servo gain')
        if not 0 <= p['servo_min'] < p['servo_offset'] < p['servo_max'] <= 1:
            raise ValueError('Invalid servo limits')
        if not 0 < p['voltage_min'] < p['voltage_max']:
            raise ValueError('Invalid voltage limits')
        if not 0 <= p['fault_brake'] <= self.g.brake_max:
            raise ValueError('Invalid fault brake')
        if p['output_enabled'] and p['speed_hard_limit'] <= self.g.speed_max:
            raise ValueError(
                f"Hardware output requires speed_max ({self.g.speed_max:g} m/s) "
                f"below the configured speed_hard_limit ({p['speed_hard_limit']:g} m/s)"
            )
        if p['reverse_tolerance'] < 0 or p['future_tolerance'] < 0:
            raise ValueError('Invalid speed/time tolerances')
        output_topics = [p[key] for key in ('current_topic', 'brake_topic', 'servo_topic',
                                           'speed_topic', 'duty_topic', 'position_topic')]
        if len(set(output_topics)) != len(output_topics) or any(not t.startswith('/') for t in output_topics):
            raise ValueError('Actuator topics must be distinct absolute names')

    def stamp_valid(self, msg, timeout):
        stamp = msg.header.stamp
        sent = stamp.sec + stamp.nanosec*1e-9
        age = self.get_clock().now().nanoseconds*1e-9 - sent
        return sent > 0 and -self.p['future_tolerance'] <= age <= timeout

    def reference_cb(self, msg):
        valid = self.stamp_valid(msg, self.p['reference_timeout'])
        valid = valid and all(math.isfinite(v) for v in (msg.drive.speed, msg.drive.steering_angle))
        valid = valid and msg.drive.speed >= 0
        self.reference = (time.monotonic(), msg) if valid else None

    def odom_cb(self, msg):
        valid = self.stamp_valid(msg, self.p['odom_timeout'])
        valid = valid and msg.child_frame_id == self.p['odom_child_frame']
        valid = valid and math.isfinite(msg.twist.twist.linear.x)
        self.odom = (time.monotonic(), msg) if valid else None

    def temperature(self, state):
        names = ('temp_fet', 'temperature_pcb', 'ntc_temp_mos1', 'ntc_temp_mos2', 'ntc_temp_mos3')
        if self.p['temperature_field'] != 'auto':
            names = (self.p['temperature_field'],)
        values = [getattr(state, name, math.nan) for name in names]
        values = [v for v in values if math.isfinite(v) and v > 1.0]
        return max(values) if values else math.nan

    def telemetry_cb(self, msg):
        s = msg.state
        valid = self.stamp_valid(msg, self.p['telemetry_timeout'])
        valid = valid and all(math.isfinite(v) for v in
                              (s.voltage_input, self.temperature(s), s.current_motor, s.current_input, s.speed))
        self.telemetry = (time.monotonic(), msg) if valid else None

    def enable_cb(self, msg):
        self.gate.enable(msg.data, time.monotonic())

    def estop_cb(self, msg):
        self.estop = msg.data

    def conflict(self, now):
        if now-self.graph_checked < 0.5:
            return self.publisher_conflict
        self.graph_checked = now
        topics = [self.p[k] for k in ('current_topic', 'brake_topic', 'servo_topic',
                                      'speed_topic', 'duty_topic', 'position_topic')]
        self.publisher_conflict = False
        for topic in topics:
            publishers = self.get_publishers_info_by_topic(topic)
            expected_own = 1 if topic in (self.p['current_topic'], self.p['brake_topic'], self.p['servo_topic']) else 0
            if len(publishers) > expected_own:
                self.publisher_conflict = True
            for info in publishers:
                own = info.node_name == self.get_name() and info.node_namespace == self.get_namespace()
                if not own:
                    self.publisher_conflict = True
        return self.publisher_conflict

    def input_error(self, now):
        if self.estop:
            return 'estop'
        for key, sample in (('reference', self.reference), ('odom', self.odom), ('telemetry', self.telemetry)):
            if sample is None or now-sample[0] > self.p[key+'_timeout']:
                return key+'_invalid_or_timeout'
            if not self.stamp_valid(sample[1], self.p[key+'_timeout']):
                return key+'_stamp_expired'
        speed = self.odom[1].twist.twist.linear.x
        if abs(speed) > self.p['speed_hard_limit']:
            return 'overspeed'
        s = self.telemetry[1].state
        if s.fault_code != 0:
            return 'vesc_fault_'+str(s.fault_code)
        if not self.p['voltage_min'] <= s.voltage_input <= self.p['voltage_max']:
            return 'battery_voltage'
        if self.temperature(s) > self.p['pcb_temp_max']:
            return 'pcb_temperature'
        if abs(s.current_motor) > self.p['motor_current_hard_limit']:
            return 'motor_overcurrent'
        return None

    def publish_motor(self, drive, brake):
        # Send ONE command type each tick. A trailing zero-current packet would
        # otherwise overwrite an active brake command inside VESC.
        if brake > 0:
            self.brake_pub.publish(Float64(data=float(brake)))
        else:
            self.current_pub.publish(Float64(data=float(drive*self.p['motor_direction'])))

    def tick(self):
        now = time.monotonic()
        dt = now-self.previous_tick
        self.previous_tick = now
        error = self.input_error(now)
        conflict = self.conflict(now) if self.p['output_enabled'] else False
        if conflict:
            error = 'actuator_publisher_conflict'
        if dt > self.p['max_loop_dt']:
            error = 'control_loop_stall'
        active = self.gate.check(now, error)
        data = {}
        if active:
            odom = self.odom[1]
            speed = odom.twist.twist.linear.x
            stamp = odom.header.stamp
            feedback_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            if not self.was_active:
                self.controller.reset(speed)
            ref = self.reference[1].drive
            data = self.controller.step(ref.speed, ref.steering_angle, speed, dt,
                                        feedback_stamp_ns=feedback_stamp_ns)
            self.publish_motor(data['drive_current'], data['brake_current'])
            servo = clip(self.p['servo_gain']*data['steering']+self.p['servo_offset'],
                         self.p['servo_min'], self.p['servo_max'])
            self.servo_pub.publish(Float64(data=float(servo)))
            data['servo'] = servo
            self.stop_until = None
            self.release_sent = False
        else:
            if self.was_active:
                if self.gate.reason != 'disabled':
                    self.get_logger().warning(
                        f'Drive interrupted: {self.gate.reason}, '
                        f'last signed current request {self.controller.current:.2f} A')
                self.stop_until = now+self.p['fault_brake_seconds']
                self.controller.reset()
            # Competing actuator owners must be stopped externally; never race
            # them with our own stop packets. Firmware timeout is the backstop.
            if not conflict and self.stop_until is not None:
                if now < self.stop_until:
                    self.publish_motor(0.0, self.p['fault_brake'])
                elif not self.release_sent:
                    self.publish_motor(0.0, 0.0)
                    self.release_sent = True
                    self.stop_until = None
        self.was_active = active
        self.sequence += 1
        data.update(state=self.gate.reason, active=active, enable_requested=self.gate.level,
                    input_error=error, output_enabled=self.p['output_enabled'],
                    sequence=self.sequence, loop_dt=dt, stamp=self.get_clock().now().nanoseconds*1e-9)
        data['reference_topic'] = self.reference_subscription.topic_name
        if self.reference is not None:
            received, reference = self.reference
            data.update(reference_input_speed=reference.drive.speed,
                        reference_input_steering=reference.drive.steering_angle,
                        reference_receipt_age_s=now-received,
                        reference_stamp_ns=(reference.header.stamp.sec * 1_000_000_000
                                            + reference.header.stamp.nanosec))
        if self.telemetry:
            s = self.telemetry[1].state
            data.update(motor_current=s.current_motor, battery_current=s.current_input,
                        voltage=s.voltage_input, erpm=s.speed, fault_code=s.fault_code)
        self.diag_pub.publish(String(data=json.dumps(data, allow_nan=False)))

    def release(self):
        if not self.release_sent and not self.publisher_conflict:
            self.publish_motor(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CurrentNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.release()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
