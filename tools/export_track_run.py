#!/usr/bin/env python3
"""Export policy samples and per-topic track telemetry from a ROS bag."""

import argparse
from bisect import bisect_right
from contextlib import ExitStack
import csv
import json
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message


TRACK_TOPICS = {
    '/scan', '/drive', '/gap_cmd', '/joy', '/control/enable', '/control/status',
    '/control/estop', '/sensors/core', '/sensors/imu', '/sensors/imu/raw',
    '/switch/scan_conditioned', '/switch/hybrid_cmd', '/switch/drive_preview',
    '/camera_cmd', '/camera/lane/status', '/camera/lane/waypoints_px',
    '/sensors/servo_position_command', '/vesc/odom', '/odom', '/tf', '/tf_static', '/rosout',
    '/track/annotation',
}
POLICY_TOPIC = '/switch/hybrid_status'
POLICY_FIELDS = (
    'bag_time_ns', 'stamp', 'model', 'model_sha256', 'observation', 'actor_action',
    'measured_speed_mps', 'choice', 'reason', 'sac', 'gap', 'speed', 'speed_limit',
    'front_m', 'sac_clearance_m', 'sac_margin_m', 'gap_clearance_m', 'gap_margin_m',
    'sac_eligible', 'actor_shielded', 'actor_path_margin_m', 'actor_path_clearance_m',
)
DIAGNOSTIC_FIELDS = {
    POLICY_TOPIC: POLICY_FIELDS[1:] + (
        'scan_age_s', 'odom_age_s', 'odom_invalid_reason', 'valid_beam_fraction',
    ),
    '/switch/status': ('state', 'mode', 'lidar_policy', 'manual_only', 'command_source', 'speed', 'steering_deg',
                       'camera_reason', 'lane_confirmed', 'walls_confirmed',
                       'scan_source_stamp_ns', 'last_aligned_scan_stamp_ns', 'scan_input_reason',
                       'scan_sector_coverage', 'scan_zero_beams', 'hardware_fault',
                       'odom_fault', 'estop', 'controller_ready', 'telemetry_ready',
                       'telemetry_header_age_s', 'telemetry_receipt_age_s'),
    '/switch/camera_frame': ('stamp_ns', 'frame_id', 'lane', 'path', 'normalized'),
}
STATUS_FIELDS = (
    'state', 'active', 'output_enabled', 'enable_requested', 'input_error',
    'reference_topic', 'reference_input_speed', 'reference_input_steering',
    'reference_receipt_age_s', 'reference_stamp_ns', 'target_speed', 'measured_speed',
    'speed_reference', 'drive_current', 'brake_current', 'drive_limit',
    'raw_current', 'ff_current', 'integral',
    'target_steering', 'servo', 'motor_current', 'battery_current', 'voltage',
    'erpm', 'fault_code', 'sequence', 'loop_dt', 'stamp', 'steering',
)
DIAGNOSTIC_FIELDS['/control/status'] = STATUS_FIELDS


class JoystickTelemetry:
    """Align the most recent joystick and drive samples to each VESC feedback message."""

    MOTOR_TOPICS = {'/commands/motor/current': 'current', '/commands/motor/brake': 'brake',
                    '/commands/motor/speed': 'speed'}
    FEEDBACK = {'motor_current_a': 'state.current_motor', 'battery_current_a': 'state.current_input',
                'erpm': 'state.speed', 'voltage_v': 'state.voltage_input', 'fault_code': 'state.fault_code',
                'vesc_stamp_sec': 'header.stamp.sec', 'vesc_stamp_nanosec': 'header.stamp.nanosec'}

    def __init__(self, odom_topic):
        self.sources = {
            '/joy': ('joy', {'joy_axes': 'axes', 'joy_buttons': 'buttons'}),
            odom_topic: ('odom', {'odom_speed_mps': 'twist.twist.linear.x'}),
            '/commands/servo/position': ('servo', {'servo_command': 'data'}),
            '/control/status': ('control', {'controller_state': 'state', 'target_speed_mps': 'target_speed',
                                             'target_steering_rad': 'target_steering', 'input_error': 'input_error'}),
            '/switch/status': ('switch', {'switch_state': 'state', 'switch_speed_mps': 'speed'}),
        }
        self.latest = {}
        self.fields = ['bag_time_ns', *self.FEEDBACK, 'motor_command_type', 'motor_command',
                       'motor_command_age_s']
        for name, fields in self.sources.values():
            self.fields.extend([*fields, f'{name}_age_s'])

    def update(self, topic, row):
        timestamp = row['bag_time_ns']
        if topic in self.MOTOR_TOPICS:
            self.latest['motor'] = (timestamp, topic, row['data'])
        elif topic in self.sources:
            name, fields = self.sources[topic]
            self.latest[name] = (timestamp, {key: row.get(field) for key, field in fields.items()})
        elif topic == '/sensors/core':
            sample = {'bag_time_ns': timestamp, **{key: row.get(field) for key, field in self.FEEDBACK.items()}}
            motor = self.latest.get('motor')
            if motor is not None and motor[0] <= timestamp:
                sample.update(motor_command_type=self.MOTOR_TOPICS[motor[1]], motor_command=motor[2],
                              motor_command_age_s=(timestamp - motor[0]) / 1e9)
            for name, _ in self.sources.values():
                previous = self.latest.get(name)
                if previous is not None and previous[0] <= timestamp:
                    sample.update(previous[1])
                    sample[f'{name}_age_s'] = (timestamp - previous[0]) / 1e9
            return sample


def json_value(value):
    if isinstance(value, dict):
        return {key: json_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_value(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def flatten(fields, prefix=''):
    for name, value in fields.items():
        key = prefix + name
        if isinstance(value, dict):
            yield from flatten(value, key + '.')
        elif isinstance(value, (list, tuple)):
            yield key, json.dumps(json_value(value), separators=(',', ':'))
        else:
            yield key, value


def message_row(topic, message, timestamp):
    row = {'bag_time_ns': timestamp}
    if topic in DIAGNOSTIC_FIELDS:
        row['data'] = message.data
        try:
            payload = json.loads(message.data)
        except ValueError:
            payload = {}
        if not isinstance(payload, dict):
            payload = {}
        for field in DIAGNOSTIC_FIELDS[topic]:
            value = payload.get(field)
            row[field] = json.dumps(value) if isinstance(value, (list, dict)) else value
    else:
        row.update(flatten(message_to_ordereddict(message)))
    return row


def export_manual_demonstrations(run, policy_path):
    csv_paths = [run / 'csv' / (name + '.csv') for name in
                 ('track__annotation', 'switch__status', 'control__status')]
    if not all(path.is_file() for path in csv_paths):
        return
    with ExitStack() as stack:
        annotations, switches, controls = [
            list(csv.DictReader(stack.enter_context(path.open(encoding='utf-8'))))
            for path in csv_paths
        ]
        samples = csv.DictReader(stack.enter_context(policy_path.open(encoding='utf-8')))
        laps, pushes, lap_starts = [], [], {}
        push_start = None
        for row in annotations:
            timestamp = int(row['bag_time_ns'])
            event, _, value = row['data'].strip().partition(' ')
            if event == 'lap_start' and value.isdigit():
                lap_starts[value] = timestamp
            elif event == 'lap_end' and value in lap_starts:
                laps.append((lap_starts.pop(value), timestamp, value))
            elif event == 'push_start' and push_start is None:
                push_start = timestamp
            elif event == 'push_end' and push_start is not None:
                pushes.append((push_start, timestamp))
                push_start = None
        if push_start is not None:
            pushes.append((push_start, math.inf))
        if not laps:
            return

        switch_times = [int(row['bag_time_ns']) for row in switches]
        control_times = [int(row['bag_time_ns']) for row in controls]
        fields = ('lap', 'bag_time_ns', 'scan_stamp', 'observation', 'manual_target_speed_mps',
                  'manual_target_steering_rad', 'measured_speed_mps', 'switch_time_ns', 'control_time_ns')
        destination = run / 'manual_demonstrations.csv'
        out = csv.DictWriter(stack.enter_context(destination.open('w', encoding='utf-8', newline='')),
                             fieldnames=fields)
        out.writeheader()
        count = 0
        for sample in samples:
            timestamp = int(sample['bag_time_ns'])
            lap = next((label for start, end, label in laps if start <= timestamp < end), None)
            if lap is None or any(start <= timestamp < end for start, end in pushes):
                continue
            s = bisect_right(switch_times, timestamp) - 1
            c = bisect_right(control_times, timestamp) - 1
            if min(s, c) < 0 or timestamp - min(switch_times[s], control_times[c]) > 150_000_000:
                continue
            switch, control = switches[s], controls[c]
            if (switch['manual_only'] != 'True' or switch['state'] != 'RUN_MANUAL'
                    or control['active'] != 'True' or not control['target_steering']
                    or float(control['target_speed'] or 0) <= 0.
                    or float(control['drive_current'] or 0) <= 0.
                    or float(control['measured_speed'] or 0) <= .06):
                continue
            out.writerow(dict(lap=lap, bag_time_ns=timestamp, scan_stamp=sample['stamp'],
                              observation=sample['observation'],
                              manual_target_speed_mps=control['target_speed'],
                              manual_target_steering_rad=control['target_steering'],
                              measured_speed_mps=control['measured_speed'],
                              switch_time_ns=switch_times[s], control_time_ns=control_times[c]))
            count += 1
        print(f'Manual demonstrations: {destination} ({count} samples)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='Run directory containing bag/metadata.yaml')
    args = parser.parse_args()
    bag = args.run / 'bag'
    if not (bag / 'metadata.yaml').is_file():
        parser.error('bag/metadata.yaml is missing. Finish the recording with Ctrl+C first.')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    manifest_path = args.run / 'manifest.json'
    manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else {}
    topics = TRACK_TOPICS | DIAGNOSTIC_FIELDS.keys() | {
        manifest.get('scan_topic'), manifest.get('odom_topic'),
    }
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in topics or t.name.startswith(('/commands/', '/sensors/', '/control/preview/commands/'))}
    if not types:
        parser.error('No track telemetry topics found in the bag.')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    output = args.run / 'csv'
    try:
        output.mkdir()
    except FileExistsError:
        parser.error(f'CSV directory already exists: {output}')
    writers = {}
    policy_writer = None
    policy_path = args.run / 'policy_steps.csv'
    joystick = JoystickTelemetry(manifest.get('odom_topic', '/vesc/odom')) if manifest.get('joystick_mode') else None
    joystick_writer = None
    joystick_path = args.run / 'joystick_telemetry.csv'
    with ExitStack() as stack:
        while reader.has_next():
            topic, data, timestamp = reader.read_next()
            row = message_row(topic, deserialize_message(data, types[topic]), timestamp)
            if topic not in writers:
                path = output / (topic.lstrip('/').replace('/', '__') + '.csv')
                stream = stack.enter_context(path.open('w', newline='', encoding='utf-8'))
                writers[topic] = csv.DictWriter(stream, fieldnames=list(row))
                writers[topic].writeheader()
            writers[topic].writerow(row)
            if joystick is not None:
                sample = joystick.update(topic, row)
                if sample is not None:
                    if joystick_writer is None:
                        stream = stack.enter_context(joystick_path.open('w', newline='', encoding='utf-8'))
                        joystick_writer = csv.DictWriter(stream, fieldnames=joystick.fields)
                        joystick_writer.writeheader()
                    joystick_writer.writerow(sample)
            if topic == POLICY_TOPIC and row['observation'] and row['actor_action']:
                if policy_writer is None:
                    stream = stack.enter_context(policy_path.open('w', newline='', encoding='utf-8'))
                    policy_writer = csv.DictWriter(stream, fieldnames=POLICY_FIELDS, extrasaction='ignore')
                    policy_writer.writeheader()
                policy_writer.writerow(row)
    print(f'CSV: {output} ({len(writers)} topics)')
    if joystick_writer is not None:
        print(f'Joystick telemetry: {joystick_path}')
    if policy_writer is not None:
        print(f'Policy samples: {policy_path}')
        export_manual_demonstrations(args.run, policy_path)
    else:
        print('No valid recorded policy observations and actions to export.')


if __name__ == '__main__':
    main()
