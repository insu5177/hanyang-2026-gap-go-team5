"""Check joystick mapping, or test VESC speed, current and steering on a stand."""

import argparse
from contextlib import ExitStack
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64


CURRENT_THROTTLE_DEADZONE = 0.20
NEUTRAL_DEADZONE = 0.10
MID_THROTTLE = 0.50
MID_THROTTLE_CURRENT_AMPS = 5.0
DEFAULT_MAX_CURRENT_AMPS = 7.0
CONTROL_PERIOD_SECONDS = 0.05
CURRENT_RISE_AMPS_PER_SECOND = 50.0
DEFAULT_DRIVER_REVERSE_LIMIT_AMPS = 5.0
STATIONARY_ERPM = 50.0
DIRECTION_NEUTRAL_SECONDS = 0.25
STARTUP_ERPM = 500.0
STARTUP_CONFIRM_SECONDS = 0.10
STARTUP_TIMEOUT_SECONDS = 1.0
FEEDBACK_TIMEOUT_SECONDS = 0.25


class JoystickTest(Node):
    def __init__(self, args):
        super().__init__('joy_vesc_test')
        self.args = args
        self.last_input = None
        self.armed = False
        self.released = False
        self.last_display = None
        self.last_motor_command = 0.0
        self.reset_current_session()
        self.feedback = None
        self.uses_current_feedback = args.max_reverse_current > 0.0 or args.running_max_current is not None
        self.subscription = self.create_subscription(Joy, '/joy', self.receive, qos_profile_sensor_data)
        if self.uses_current_feedback:
            from vesc_msgs.msg import VescStateStamped

            self.create_subscription(VescStateStamped, '/sensors/core', self.receive_feedback, qos_profile_sensor_data)
        if args.mode:
            motor_topic = f'/commands/motor/{args.mode}'
            self.motor = self.create_publisher(Float64, motor_topic, 1)
            if args.direction_brake_current:
                self.brake = self.create_publisher(Float64, '/commands/motor/brake', 1)
            self.servo = self.create_publisher(Float64, '/commands/servo/position', 1)
            self.timer = self.create_timer(CONTROL_PERIOD_SECONDS, self.tick)
            full_throttle = (f'{args.max_current:g} A' if args.mode == 'current'
                             else f'{args.max_erpm:g} ERPM')
            self.get_logger().info(f'Full forward throttle: {full_throttle} on {motor_topic}')

    def receive(self, msg):
        try:
            steer = msg.axes[self.args.steer_axis]
            if self.args.alternate_steer_axis is not None:
                alternate = msg.axes[self.args.alternate_steer_axis]
                if not math.isfinite(alternate) or abs(alternate) > 1.0:
                    self.stop()
                    return
                if abs(alternate) > max(0.15, abs(steer)):
                    steer = alternate
            if self.args.dpad_steer_axis is not None:
                pad = msg.axes[self.args.dpad_steer_axis]
                if not math.isfinite(pad) or abs(pad) > 1:
                    self.stop()
                    return
                if abs(pad) > 0.5:
                    steer = pad
            throttle = msg.axes[self.args.throttle_axis]
            held = msg.buttons[self.args.enable_button] == 1
        except IndexError:
            self.stop()
            return
        if not all(math.isfinite(value) and abs(value) <= 1.0 for value in (steer, throttle)):
            self.stop()
            return
        now = time.monotonic()
        if self.last_input is None or now - self.last_input[0] > 0.25:
            self.stop()
        self.last_input = now, steer, throttle
        if not held:
            if self.armed and self.args.mode:
                self.publish_motor(0.0)
                if not self.args.independent_steering:
                    self.servo.publish(Float64(data=self.args.servo_center))
            self.released = True
            self.armed = False
            self.reset_current_session()
        elif self.released:
            self.armed = abs(throttle) <= NEUTRAL_DEADZONE
            self.released = False
        display = round(steer, 1), round(throttle, 1), held, self.armed
        if display != self.last_display:
            self.last_display = display
            print(f'steer={display[0]:+.1f} throttle={display[1]:+.1f} '
                  f'button={int(held)} armed={int(self.armed)}', flush=True)

    def tick(self):
        now = time.monotonic()
        if self.last_input is None or now - self.last_input[0] > 0.25:
            self.stop()
            return
        _, steer, throttle = self.last_input
        if self.armed or self.args.independent_steering:
            command = self.args.servo_center + self.args.servo_span * steer
            command = max(self.args.servo_min, min(self.args.servo_max, command))
            self.servo.publish(Float64(data=command))
        if self.armed:
            if self.args.mode == 'current':
                pulse_duration = self.args.current_pulse_seconds
                if (self.pulse_started is not None
                        and now - self.pulse_started >= pulse_duration):
                    self.stop()
                    self.get_logger().info('Current pulse ended. Release LB before rearming.')
                    return
                motor_command = self.current_command(throttle, now)
                if motor_command is None:
                    return
                if pulse_duration is not None and motor_command != 0.0 and self.pulse_started is None:
                    self.pulse_started = now
            else:
                target = self.speed_target(throttle)
                # Recovered acceleration 3 m/s² and gain 3334 ERPM/(m/s).
                max_step = 3.0 * 3334.0 * CONTROL_PERIOD_SECONDS
                delta = target - self.last_motor_command
                motor_command = self.last_motor_command + max(-max_step, min(delta, max_step))
                if target == 0.0:
                    motor_command = 0.0
            self.publish_motor(motor_command, brake=self.brake_requested)

    def receive_feedback(self, msg):
        self.feedback = time.monotonic(), msg.state.speed, msg.state.fault_code

    def valid_feedback(self, now):
        feedback = self.feedback
        if (feedback is not None and now - feedback[0] <= FEEDBACK_TIMEOUT_SECONDS
                and math.isfinite(feedback[1]) and feedback[2] == 0):
            return feedback
        return None

    def current_command(self, throttle, now):
        self.brake_requested = False
        if abs(throttle) <= CURRENT_THROTTLE_DEADZONE:
            self.pending_direction = 0
            self.stationary_since = None
            feedback = self.valid_feedback(now)
            if ((self.direction or self.direction_warning) and abs(throttle) <= NEUTRAL_DEADZONE
                    and feedback is not None and abs(feedback[1]) <= STATIONARY_ERPM):
                if self.neutral_since is None:
                    self.neutral_since = now
                elif now - self.neutral_since >= DIRECTION_NEUTRAL_SECONDS:
                    self.reset_current_direction()
                    self.get_logger().info('Stopped in neutral. Either direction is available.')
            else:
                self.neutral_since = None
            return 0.0
        self.neutral_since = None
        direction = 1 if throttle > 0.0 else -1
        if direction < 0 and self.args.max_reverse_current == 0.0:
            return 0.0

        if self.uses_current_feedback:
            feedback = self.valid_feedback(now)
            if feedback is None:
                self.stop()
                self.get_logger().warning('VESC feedback unavailable or faulted. Release LB to rearm.')
                return None
            erpm = feedback[1]
            if self.args.coast_direction_change and (
                    self.pending_direction or (self.direction != direction and
                    (self.direction != 0 or abs(erpm) > STATIONARY_ERPM))):
                if self.pending_direction != direction:
                    self.get_logger().info(f'Direction requested. Waiting for standstill (brake {self.args.direction_brake_current:g} A).')
                    self.pending_direction = direction
                    self.stationary_since = None
                if abs(erpm) > STATIONARY_ERPM:
                    self.brake_requested = self.args.direction_brake_current > 0
                    self.stationary_since = None
                    return 0.0
                if self.stationary_since is None:
                    self.stationary_since = feedback[0]
                if feedback[0] - self.stationary_since < DIRECTION_NEUTRAL_SECONDS:
                    return 0.0
                self.get_logger().info(f'Standstill confirmed. Starting direction {direction:+d}.')
                self.reset_current_direction()
            if self.direction_warning:
                return 0.0
            if self.direction != direction:
                if self.direction != 0 or abs(erpm) > STATIONARY_ERPM:
                    if self.args.neutral_direction_change:
                        if not self.direction_warning:
                            self.get_logger().info('Center throttle until stopped, then select direction. LB may stay held.')
                            self.direction_warning = True
                        return 0.0
                    self.stop()
                    self.get_logger().info('Stop and release LB before selecting a new direction.')
                    return None
                self.direction = direction

        max_step = self.args.current_rise_rate * CONTROL_PERIOD_SECONDS
        travel = (abs(throttle) - CURRENT_THROTTLE_DEADZONE) / (1.0 - CURRENT_THROTTLE_DEADZONE)
        running_limit = (self.args.running_max_current if direction > 0
                         else self.args.reverse_running_max_current)
        if direction > 0 or self.args.symmetric_current:
            startup_command = direction * self.forward_current(abs(throttle))
        else:
            start = self.args.reverse_start_current
            requested = start + (self.args.max_reverse_current - start) * travel
            startup_command = -min(requested, abs(self.last_motor_command) + max_step)
        if running_limit is None:
            return startup_command

        if not self.running_current:
            if self.startup_started is None:
                self.startup_started = now
            if direction * erpm >= STARTUP_ERPM:
                if self.rolling_since is None:
                    self.rolling_since = feedback[0]
                self.running_current = (
                    feedback[0] - self.rolling_since >= self.args.startup_confirm_seconds
                )
            else:
                self.rolling_since = None
            if not self.running_current:
                elapsed = now - self.startup_started
                if elapsed < STARTUP_TIMEOUT_SECONDS:
                    return startup_command
                # A late start can finish its speed confirmation at running current.
                # The high-current startup interval still ends at the original deadline.
                if self.args.continue_after_startup_timeout:
                    self.running_current = True
                    self.get_logger().info(f'Startup window ended. Continuing at up to {running_limit:g} A.')
                elif (self.rolling_since is None
                      or elapsed >= STARTUP_TIMEOUT_SECONDS + self.args.startup_confirm_seconds):
                    self.stop()
                    self.get_logger().warning('Startup timed out. Release LB before retrying.')
                    return None
            else:
                self.blend_running = self.args.blend_running_current
                self.get_logger().info(
                    f'Rolling detected at {erpm:.0f} ERPM. Running current limit '
                    f'is {running_limit:g} A.')

        floor = self.args.min_running_current
        requested = floor + (running_limit - floor) * travel
        if self.blend_running:
            # Blend only the handover after confirmed rotation.
            previous = abs(self.last_motor_command)
            requested = max(requested, previous - 64.0 * CONTROL_PERIOD_SECONDS)
            self.blend_running = requested > running_limit
        return direction * min(requested, abs(self.last_motor_command) + max_step)

    def speed_target(self, throttle):
        if abs(throttle) <= NEUTRAL_DEADZONE:
            return 0.0
        if throttle < 0.0:
            return self.args.max_erpm * throttle
        start = max(self.args.forward_start_erpm, self.args.max_erpm * NEUTRAL_DEADZONE)
        travel = (throttle - NEUTRAL_DEADZONE) / (1.0 - NEUTRAL_DEADZONE)
        return start + (self.args.max_erpm - start) * travel

    def forward_current(self, throttle):
        if throttle <= CURRENT_THROTTLE_DEADZONE:
            return 0.0
        mid_current = MID_THROTTLE_CURRENT_AMPS * min(
            1.0, self.args.max_current / DEFAULT_MAX_CURRENT_AMPS)
        if throttle <= MID_THROTTLE:
            travel = (throttle - CURRENT_THROTTLE_DEADZONE) / (MID_THROTTLE - CURRENT_THROTTLE_DEADZONE)
            requested = mid_current * travel
        else:
            travel = (throttle - MID_THROTTLE) / (1.0 - MID_THROTTLE)
            requested = mid_current + travel * (self.args.max_current - mid_current)
        start = self.args.forward_start_current
        requested = start + (self.args.max_current - start) * requested / self.args.max_current
        max_increase = self.args.current_rise_rate * CONTROL_PERIOD_SECONDS
        return min(requested, abs(self.last_motor_command) + max_increase)

    def publish_motor(self, motor_command, brake=False):
        if brake:
            self.brake.publish(Float64(data=self.args.direction_brake_current))
        else:
            self.motor.publish(Float64(data=motor_command))
        self.last_motor_command = motor_command

    def stop(self):
        if self.args.mode and self.last_input is not None and (self.armed or self.args.independent_steering):
            self.servo.publish(Float64(data=self.args.servo_center))
        if self.args.mode and self.armed:
            self.publish_motor(0.0)
        self.last_input = None
        self.armed = False
        self.released = False
        self.reset_current_session()

    def reset_current_session(self):
        self.brake_requested = False
        self.pulse_started = None
        self.reset_current_direction()

    def reset_current_direction(self):
        self.direction = 0
        self.pending_direction = 0
        self.stationary_since = None
        self.direction_warning = False
        self.neutral_since = None
        self.startup_started = None
        self.rolling_since = None
        self.running_current = False
        self.blend_running = False


def check_driver_current_limits(args):
    from rcl_interfaces.msg import ParameterType
    from rcl_interfaces.srv import GetParameters

    checker = rclpy.create_node('joy_vesc_current_limit_check')
    try:
        client = checker.create_client(GetParameters, '/vesc_driver_node/get_parameters')
        if not client.wait_for_service(timeout_sec=5.0):
            raise SystemExit('VESC driver parameters are unavailable. Start the driver in terminal 1.')
        request = GetParameters.Request(names=['current_min', 'current_max'])
        future = client.call_async(request)
        rclpy.spin_until_future_complete(checker, future, timeout_sec=5.0)
        if not future.done() or future.exception() is not None:
            raise SystemExit('Could not read the VESC driver current limits.')
        result = future.result()
        if len(result.values) != 2 or any(value.type != ParameterType.PARAMETER_DOUBLE for value in result.values):
            raise SystemExit('VESC driver did not report numeric current limits.')
        minimum, maximum = (value.double_value for value in result.values)
        if not (math.isfinite(minimum) and math.isfinite(maximum)
                and minimum <= -args.max_reverse_current and maximum >= args.max_current):
            raise SystemExit(f'Requested current exceeds the VESC driver range [{minimum:g}, {maximum:g}] A.')
        print(f'VESC driver current range: [{minimum:g}, {maximum:g}] A.', flush=True)
    finally:
        checker.destroy_node()


def load_steering_config(path):
    try:
        import yaml
    except ImportError as exc:
        raise ValueError('install python3-yaml to use --steering-config') from exc

    try:
        with path.open(encoding='utf-8') as stream:
            params = yaml.safe_load(stream)['current_controller']['ros__parameters']
        center, gain, lower, upper, max_angle = (
            params[key] for key in ('servo_offset', 'servo_gain', 'servo_min', 'servo_max', 'steering_max')
        )
    except (OSError, KeyError, TypeError, yaml.YAMLError) as exc:
        raise ValueError(f'{path}: cannot load current_controller steering settings ({exc})') from exc

    if not all(type(value) in (int, float) and math.isfinite(value)
               for value in (center, gain, lower, upper, max_angle)):
        raise ValueError(f'{path}: steering settings must be finite numbers')
    span = gain * max_angle
    if not 0 <= lower < center < upper <= 1 or max_angle <= 0 or span == 0 or not math.isfinite(span):
        raise ValueError(f'{path}: expected ordered servo limits in [0, 1], nonzero gain, and positive steering_max')
    return center, span, lower, upper


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--steer-axis', type=int, default=0)
    parser.add_argument('--independent-steering', action='store_true',
                        help='Allow steering with fresh joystick input while motor drive is disarmed')
    parser.add_argument('--dpad-steer-axis', type=int, help='Horizontal D-pad axis for full steering')
    parser.add_argument('--alternate-steer-axis', type=int,
                        help='Second horizontal stick axis, used when deflected farther than the primary')
    parser.add_argument('--blend-running-current', action='store_true',
                        help='Reduce startup current progressively after confirmed rotation')
    parser.add_argument('--throttle-axis', type=int, default=4)
    parser.add_argument('--enable-button', type=int, default=4)
    steering = parser.add_mutually_exclusive_group()
    steering.add_argument('--servo-center', type=float,
                          help='Servo command for straight steering (default: 0.5304)')
    steering.add_argument('--steering-config', type=Path,
                          help='ROS control YAML shared with team_control.launch.py')
    parser.add_argument('--servo-span', type=float,
                        help='Normalized servo travel from center at full stick (default: 0.12)')
    parser.add_argument('--max-erpm', type=float, default=500.0,
                        help='Maximum absolute motor speed in --drive mode')
    parser.add_argument('--forward-start-erpm', type=float, default=0.0,
                        help='Forward speed target just above neutral in --drive mode')
    parser.add_argument('--max-current', type=float, default=DEFAULT_MAX_CURRENT_AMPS,
                        help='Full forward throttle in motor amps in --current mode (default: 7)')
    parser.add_argument('--forward-start-current', type=float, default=0.0,
                        help='Forward motor current target just above the throttle deadzone in --current mode')
    parser.add_argument('--running-max-current', type=float,
                        help='Lower forward current limit after startup in --current mode')
    parser.add_argument('--max-reverse-current', type=float, default=0.0,
                        help='Maximum reverse current magnitude in --current mode (default: disabled)')
    parser.add_argument('--reverse-start-current', type=float, default=0.0,
                        help='Reverse current magnitude just above the throttle deadzone')
    parser.add_argument('--reverse-running-max-current', type=float,
                        help='Lower reverse current magnitude limit after startup')
    parser.add_argument('--min-running-current', type=float, default=0.0,
                        help='Minimum current magnitude at nonneutral throttle after startup')
    parser.add_argument('--current-rise-rate', type=float, default=CURRENT_RISE_AMPS_PER_SECOND,
                        help='Maximum rise in commanded current magnitude, in A/s (default: 50)')
    parser.add_argument('--current-pulse-seconds', type=float,
                        help='Time from first nonzero current command to automatic stop; release LB to rearm')
    parser.add_argument('--startup-confirm-seconds', type=float, default=STARTUP_CONFIRM_SECONDS,
                        help='Time above the startup ERPM threshold before changing to running current')
    parser.add_argument('--continue-after-startup-timeout', action='store_true',
                        help='Switch to the running limit at the startup deadline even if speed is low')
    parser.add_argument('--log-csv', type=Path, help='Record VESC commands and feedback to a new CSV file')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--drive', dest='mode', action='store_const', const='speed',
                       help='Publish speed and steering commands')
    modes.add_argument('--current', dest='mode', action='store_const', const='current',
                       help='Publish motor current and steering commands')
    direction_modes = parser.add_mutually_exclusive_group()
    direction_modes.add_argument('--coast-direction-change', action='store_true',
                                 help='Hold the requested direction while coasting to rest before restarting')
    direction_modes.add_argument('--neutral-direction-change', action='store_true',
                        help='Keep LB armed on a blocked direction change and output zero until neutral at rest')
    parser.add_argument('--symmetric-current', action='store_true',
                        help='Use the same current profile in reverse as forward')
    parser.add_argument('--direction-brake-current', type=float, default=0.0,
                        help='Motor braking current while waiting for a direction change, in A')
    args = parser.parse_args()
    if args.steering_config is not None:
        if args.servo_span is not None:
            parser.error('--servo-span cannot be used with --steering-config')
        try:
            args.servo_center, args.servo_span, args.servo_min, args.servo_max = load_steering_config(
                args.steering_config)
        except ValueError as exc:
            parser.error(str(exc))
    else:
        if args.servo_center is None:
            args.servo_center = 0.5304
        if not 0.15 < args.servo_center < 0.85:
            parser.error('--servo-center must be between the VESC servo limits (0.15 and 0.85)')
        if args.servo_span is not None and not 0.0 < args.servo_span <= min(
                args.servo_center - 0.15, 0.85 - args.servo_center):
            parser.error('--servo-span must be positive and keep both endpoints within [0.15, 0.85]')
        args.servo_span = -0.12 if args.servo_span is None else -args.servo_span
        args.servo_min, args.servo_max = 0.0, 1.0
    if not math.isfinite(args.direction_brake_current) or args.direction_brake_current < 0:
        parser.error('--direction-brake-current must be finite and nonnegative')
    if any(axis is not None and (axis < 0 or axis == args.throttle_axis)
           for axis in (args.alternate_steer_axis, args.dpad_steer_axis)):
        parser.error('Alternate steering axis must be nonnegative and distinct from throttle')
    if args.direction_brake_current and not (
        args.mode == 'current' and args.coast_direction_change and
        (args.symmetric_current or args.max_reverse_current > 0)
    ):
        parser.error('--direction-brake-current requires bidirectional current and --coast-direction-change')
    if args.symmetric_current:
        if args.mode != 'current' or (args.max_reverse_current or args.reverse_start_current
                                      or args.reverse_running_max_current is not None):
            parser.error('--symmetric-current requires --current and replaces the separate reverse settings')
        args.max_reverse_current = args.max_current
        args.reverse_start_current = args.forward_start_current
        args.reverse_running_max_current = args.running_max_current
    if min(args.steer_axis, args.throttle_axis, args.enable_button) < 0:
        parser.error('Axis and button indices must be nonnegative')
    if not math.isfinite(args.max_erpm) or args.max_erpm <= 0:
        parser.error('--max-erpm must be finite and positive')
    if not 0.0 <= args.forward_start_erpm <= args.max_erpm:
        parser.error('--forward-start-erpm must be between zero and --max-erpm')
    if not math.isfinite(args.max_current) or args.max_current <= 0:
        parser.error('--max-current must be finite and positive')
    if not math.isfinite(args.current_rise_rate) or args.current_rise_rate <= 0:
        parser.error('--current-rise-rate must be finite and positive')
    if not math.isfinite(args.startup_confirm_seconds) or args.startup_confirm_seconds <= 0:
        parser.error('--startup-confirm-seconds must be finite and positive')
    if not 0.0 <= args.forward_start_current <= args.max_current:
        parser.error('--forward-start-current must be between zero and --max-current')
    if not math.isfinite(args.max_reverse_current) or args.max_reverse_current < 0.0:
        parser.error('--max-reverse-current must be finite and nonnegative')
    if not 0.0 <= args.reverse_start_current <= args.max_reverse_current:
        parser.error('--reverse-start-current must be between zero and --max-reverse-current')
    if args.running_max_current is not None and not 0.0 < args.running_max_current < args.max_current:
        parser.error('--running-max-current must be positive and below --max-current')
    if (args.reverse_running_max_current is not None
            and not 0.0 < args.reverse_running_max_current < args.max_reverse_current):
        parser.error('--reverse-running-max-current must be positive and below --max-reverse-current')
    if args.min_running_current != 0.0:
        limits = (args.running_max_current, args.reverse_running_max_current)
        if (not math.isfinite(args.min_running_current) or args.min_running_current < 7.0
                or any(limit is not None and args.min_running_current > limit for limit in limits)
                or all(limit is None for limit in limits)):
            parser.error('--min-running-current requires a running profile and must be from 7 A up to its running limit')
        if any(limit is not None and start < args.min_running_current for limit, start in zip(
            limits, (args.forward_start_current, args.reverse_start_current),
        )):
            parser.error('Startup current must be at least --min-running-current for each running profile')
    if args.mode != 'current' and (args.max_reverse_current or args.running_max_current is not None):
        parser.error('Running and reverse current limits require --current')
    if args.continue_after_startup_timeout and (
        args.mode != 'current' or (args.running_max_current is None and args.reverse_running_max_current is None)
    ):
        parser.error('--continue-after-startup-timeout requires a running current limit in --current mode')
    if args.current_pulse_seconds is not None and (
        args.mode != 'current' or not math.isfinite(args.current_pulse_seconds)
        or args.current_pulse_seconds <= 0
    ):
        parser.error('--current-pulse-seconds requires --current and a positive finite duration')
    with ExitStack() as stack:
        stream = None
        if args.log_csv is not None:
            from record_vesc_telemetry import attach_recorder

            args.log_csv.parent.mkdir(parents=True, exist_ok=True)
            try:
                stream = stack.enter_context(args.log_csv.open('x', newline='', buffering=1))
            except FileExistsError:
                parser.error(f'Output already exists: {args.log_csv}')
        rclpy.init(args=[], signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        node = None
        try:
            if (args.symmetric_current or args.max_reverse_current > DEFAULT_DRIVER_REVERSE_LIMIT_AMPS
                    or args.min_running_current):
                check_driver_current_limits(args)
            node = JoystickTest(args)
            if stream is not None:
                attach_recorder(node, stream)
                print(f'Recording VESC telemetry to {args.log_csv}', flush=True)
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            if node is not None:
                node.stop()
                node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
