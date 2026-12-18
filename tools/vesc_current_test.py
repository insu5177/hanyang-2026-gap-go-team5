"""Ramp to a current or electrical RPM setpoint on a stand, then send zero."""

import argparse
import math
import statistics
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--current', type=float, help='Motor current in A (default: +6)')
    mode.add_argument('--erpm', type=float, help='Motor electrical RPM')
    args = parser.parse_args()
    speed_mode = args.erpm is not None
    target = args.erpm if speed_mode else args.current
    if target is None:
        target = 6.0
    if not math.isfinite(target):
        parser.error('Setpoint must be finite')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('vesc_current_test')
    topic = '/commands/motor/speed' if speed_mode else '/commands/motor/current'
    unit = 'ERPM' if speed_mode else 'A'
    publisher = node.create_publisher(Float64, topic, 10)
    feedback = []
    node.create_subscription(VescStateStamped, '/sensors/core', lambda msg: feedback.append(msg.state),
                             qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 8.0
        while True:
            subscribers = node.get_subscriptions_info_by_topic(topic)
            drivers = [endpoint for endpoint in subscribers
                       if endpoint.node_name == 'vesc_driver_node']
            if len(drivers) > 1:
                raise SystemExit('Multiple VESC drivers found. No motor command sent.')
            if len(drivers) == 1 and publisher.get_subscription_count() > 0:
                break
            if time.monotonic() >= deadline:
                names = ', '.join(endpoint.node_name for endpoint in subscribers) or 'none'
                raise SystemExit(f'No matching VESC driver. Subscribers: {names}. '
                                 'No motor command sent.')
            rclpy.spin_once(node, timeout_sec=0.1)
        # The VESC accepts only one motor mode at a time.
        for name in ('current', 'speed', 'brake', 'duty_cycle', 'position'):
            motor_topic = '/commands/motor/' + name
            endpoints = node.get_publishers_info_by_topic(motor_topic)
            expected = 1 if motor_topic == topic else 0
            if len(endpoints) > expected or any(
                endpoint.node_name != node.get_name() or endpoint.node_namespace != node.get_namespace()
                for endpoint in endpoints
            ):
                raise SystemExit(f'Another publisher on {motor_topic}. Stop it before testing.')
        try:
            print(f'Target {target:+g} {unit} on {topic}, 20 commands at 10 Hz.', flush=True)
            settled = []
            # Use the recovered ramp for ordinary test values and reach the target
            # within the first second of the two-second pulse.
            step = max(1000.2 if speed_mode else 5.0, abs(target) / 10)
            for index in range(1, 21):
                command = math.copysign(min(abs(target), step * index), target)
                publisher.publish(Float64(data=command))
                feedback.clear()
                end = time.monotonic() + 0.1
                while (remaining := end - time.monotonic()) > 0:
                    rclpy.spin_once(node, timeout_sec=remaining)
                    if feedback and feedback[-1].fault_code:
                        raise SystemExit(f'Vesc fault {feedback[-1].fault_code} during test')
                if index > 10 and command == target:
                    settled.extend(feedback)
        finally:
            for _ in range(5):
                publisher.publish(Float64(data=0.0))
                time.sleep(0.05)
            print(f'Sent 0 {unit}.', flush=True)
        if settled:
            motor_amps = statistics.median(sample.current_motor for sample in settled)
            erpm = statistics.median(sample.speed for sample in settled)
            print(f'Final second median: {motor_amps:+.2f} A motor current, {erpm:+.0f} measured ERPM.',
                  flush=True)
        else:
            print('No VESC feedback received during the final second.', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
