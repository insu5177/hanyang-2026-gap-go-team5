"""Record VESC feedback and the latest observed motor commands in a CSV."""

import argparse
import csv
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped


def attach_recorder(node, stream):
    writer = csv.writer(stream)
    writer.writerow([
        'elapsed_s', 'vesc_stamp_s', 'motor_current_a', 'battery_current_a',
        'measured_erpm', 'battery_voltage_v', 'fault_code',
        'last_speed_command_erpm', 'speed_command_age_s',
        'last_current_command_a', 'current_command_age_s',
        'last_brake_command_a', 'brake_command_age_s',
        'servo_command', 'servo_command_age_s', 'driver_servo_command', 'driver_servo_command_age_s',
    ])
    started = time.monotonic()
    commands = {}

    def remember(mode, msg):
        commands[mode] = (msg.data, time.monotonic())

    def latest(mode, now):
        sample = commands.get(mode)
        return ('', '') if sample is None else (sample[0], round(now - sample[1], 6))

    def record(msg):
        now = time.monotonic()
        stamp = msg.header.stamp
        state = msg.state
        writer.writerow([
            round(now - started, 6), f'{stamp.sec}.{stamp.nanosec:09d}',
            state.current_motor, state.current_input, state.speed,
            state.voltage_input, state.fault_code,
            *latest('speed', now), *latest('current', now), *latest('brake', now),
            *latest('servo', now), *latest('driver_servo', now),
        ])

    node.create_subscription(VescStateStamped, '/sensors/core', record, qos_profile_sensor_data)
    for mode, topic in [('servo', '/commands/servo/position'), ('driver_servo', '/sensors/servo_position_command')]:
        node.create_subscription(Float64, topic, lambda msg, mode=mode: remember(mode, msg), qos_profile_sensor_data)
    for mode in ('speed', 'current', 'brake'):
        node.create_subscription(
            Float64, f'/commands/motor/{mode}',
            lambda msg, mode=mode: remember(mode, msg), qos_profile_sensor_data,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='Path to a new CSV file')
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    try:
        stream = args.output.open('x', newline='', buffering=1)
    except FileExistsError:
        parser.error(f'Output already exists: {args.output}')

    with stream:
        rclpy.init(args=[])
        node = rclpy.create_node('vesc_telemetry_recorder')
        try:
            attach_recorder(node, stream)
            print(f'Recording VESC telemetry to {args.output}. Ctrl+C to finish.', flush=True)
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
