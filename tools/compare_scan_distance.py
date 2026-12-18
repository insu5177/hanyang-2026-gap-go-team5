#!/usr/bin/env python3
"""Append one stationary LiDAR distance comparison to a CSV file."""

import argparse
import csv
import math
from pathlib import Path
from statistics import median
from time import monotonic

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_file', type=Path)
    parser.add_argument('setup', choices=('straight', 'circle'))
    parser.add_argument('target', help='Label for the wall position or target')
    parser.add_argument('angle_deg', type=float, help='Target bearing in laser_frame')
    parser.add_argument('actual_m', type=float, help='Measured distance along that bearing')
    args = parser.parse_args()
    if not math.isfinite(args.angle_deg) or not -180 <= args.angle_deg <= 180:
        parser.error('angle_deg must be between -180 and 180')
    if not math.isfinite(args.actual_m) or args.actual_m <= 0:
        parser.error('actual_m must be finite and positive')

    readings = []
    beam_angles = []
    stamps = []
    target_angle = math.radians(args.angle_deg)

    def collect(scan):
        if not scan.ranges or scan.angle_increment <= 0:
            return
        index = round((target_angle - scan.angle_min) / scan.angle_increment)
        if not 0 <= index < len(scan.ranges):
            return
        beam_angles.append(math.degrees(scan.angle_min + index * scan.angle_increment))
        stamp = scan.header.stamp
        stamps.append(stamp.sec * 1_000_000_000 + stamp.nanosec)
        distance = scan.ranges[index]
        if math.isfinite(distance) and distance > 0 and scan.range_min <= distance <= scan.range_max:
            readings.append(distance)

    rclpy.init()
    node = rclpy.create_node('compare_scan_distance')
    try:
        node.create_subscription(LaserScan, '/scan', collect, qos_profile_sensor_data)
        deadline = monotonic() + 8
        while len(stamps) < 30 and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    measured = round(median(readings), 4) if readings else None
    error = round(measured - args.actual_m, 4) if measured is not None else None
    row = {
        'setup': args.setup,
        'target': args.target,
        'target_deg': args.angle_deg,
        'actual_m': args.actual_m,
        'beam_deg': round(median(beam_angles), 3) if beam_angles else None,
        'lidar_median_m': measured,
        'lidar_minus_actual_m': error,
        'valid_frames': len(readings),
        'sampled_frames': len(stamps),
        'first_scan_stamp_ns': stamps[0] if stamps else None,
        'last_scan_stamp_ns': stamps[-1] if stamps else None,
        'notes': '',
    }
    args.csv_file.parent.mkdir(parents=True, exist_ok=True)
    with args.csv_file.open('a', newline='', encoding='utf-8') as file:
        writer = csv.DictWriter(file, fieldnames=list(row))
        if file.tell() == 0:
            writer.writeheader()
        writer.writerow(row)
    print(f'valid={len(readings)}/{len(stamps)} lidar_m={measured} error_m={error}')
    return 0 if readings else 1


if __name__ == '__main__':
    raise SystemExit(main())
