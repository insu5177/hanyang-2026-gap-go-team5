#!/usr/bin/env python3
"""Compare LiDAR ranges against a flat target at measured distances."""
import argparse
import csv
import math
from pathlib import Path
from statistics import median
from time import monotonic

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

PREVIEW_SCALE = 0.989089937
CELL_M = 0.60
BEARINGS = (0, 90, 180, -90)
ROTATION_BEARINGS = (0, -45, -90, 45, 90)
FIELDS = (
    'session_utc', 'cells', 'bearing_deg', 'beam_offset_deg', 'beam_deg',
    'actual_normal_m', 'expected_ray_m', 'raw_m', 'raw_error_m',
    'scale', 'corrected_m', 'corrected_error_m', 'corrected_error_pct',
    'intensity_median', 'valid_frames', 'sampled_frames', 'raw_hits',
    'corrected_hits', 'first_scan_stamp_ns', 'last_scan_stamp_ns',
)


def wrap_angle(angle):
    return (angle + 180) % 360 - 180


def capture(node, bearing, offsets, actual, scale):
    observations = {offset: [] for offset in offsets}
    stamps = []

    def receive(scan):
        step = math.degrees(scan.angle_increment)
        if not math.isfinite(step) or step <= 0 or not scan.ranges:
            return
        origin = math.degrees(scan.angle_min)
        center = origin + step * (len(scan.ranges) - 1) / 2
        stamps.append(scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec)
        for offset in offsets:
            target = center + wrap_angle(bearing + offset - center)
            index = round((target - origin) / step)
            if not 0 <= index < len(scan.ranges):
                continue
            beam = origin + index * step
            reading = scan.ranges[index]
            if not math.isfinite(reading) or reading <= 0 or not scan.range_min <= reading <= scan.range_max:
                continue
            intensity = scan.intensities[index] if index < len(scan.intensities) else None
            expected = actual / math.cos(math.radians(wrap_angle(beam - bearing)))
            observations[offset].append((wrap_angle(beam), expected, reading, intensity))

    sub = node.create_subscription(LaserScan, '/scan', receive, qos_profile_sensor_data)
    try:
        deadline = monotonic() + 8
        while len(stamps) < 30 and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_subscription(sub)

    for offset, samples in observations.items():
        beam = wrap_angle(bearing + offset)
        expected = actual / math.cos(math.radians(offset))
        raw = corrected = raw_error = corrected_error = percentage = intensity = None
        raw_hits = corrected_hits = 0
        if samples:
            beam = wrap_angle(bearing + median(wrap_angle(point[0] - bearing) for point in samples))
            expected = median(point[1] for point in samples)
            raw = median(point[2] for point in samples)
            corrected = scale * raw
            raw_error = median(point[2] - point[1] for point in samples)
            corrected_error = median(scale * point[2] - point[1] for point in samples)
            percentage = 100 * corrected_error / expected
            intensities = [point[3] for point in samples
                           if point[3] is not None and math.isfinite(point[3])]
            if intensities:
                intensity = median(intensities)
            for _, ref, reading, _ in samples:
                tolerance = max(0.03, 0.02 * ref)
                raw_hits += abs(reading - ref) <= tolerance
                corrected_hits += abs(scale * reading - ref) <= tolerance
        yield (
            offset, beam, actual, expected, raw, raw_error, scale, corrected,
            corrected_error, percentage, intensity, len(samples), len(stamps),
            raw_hits, corrected_hits, stamps[0] if stamps else None,
            stamps[-1] if stamps else None,
        )


def read_distance(cells, bearing, rotate_car):
    position = (f'차량 회전 {-bearing:+d}° (좌회전 +, 우회전 −), 스캔 {bearing:+d}°'
                if rotate_car else f'표적 방향 {bearing:+d}°')
    while True:
        entered = input(f'{cells}칸({CELL_M * cells:.2f} m 기준), {position} | '
                        'LiDAR 중심~판 수직 실측(m). s=건너뛰기, q=종료: ').strip()
        if entered == 'q':
            raise EOFError
        if entered == 's':
            return None
        try:
            distance = float(entered)
        except ValueError:
            distance = 0
        if math.isfinite(distance) and distance > 0:
            return distance
        print('줄자로 잰 양의 거리를 m 단위로 입력하세요.')


def main():
    from datetime import datetime, timezone

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--cells', type=int, nargs='+', default=[2],
                        help='Radii in 60 cm cells. Default: 2.')
    parser.add_argument('--side-angle', type=float, default=0.0,
                        help='Also sample ±this angle around each target. Default: 0.')
    parser.add_argument('--rotate-car', action='store_true',
                        help='Keep the target fixed and rotate the car through 0, ±45 and ±90 degrees.')
    parser.add_argument('--scale', type=float, default=PREVIEW_SCALE,
                        help='Distance multiplier. Use 1 if /scan is already corrected.')
    args = parser.parse_args()
    if any(cells <= 0 for cells in args.cells):
        parser.error('--cells must be positive')
    if not math.isfinite(args.side_angle) or not 0 <= args.side_angle <= 30:
        parser.error('--side-angle must be between 0 and 30')
    if not math.isfinite(args.scale) or args.scale <= 0:
        parser.error('--scale must be finite and positive')
    bearings = ROTATION_BEARINGS if args.rotate_car else BEARINGS
    offsets = (-args.side_angle, 0, args.side_angle) if args.side_angle else (0,)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    session = datetime.now(timezone.utc).isoformat(timespec='seconds')
    with args.output.open('a+', newline='', encoding='utf-8') as file:
        file.seek(0)
        header = next(csv.reader(file), [])
        if header and tuple(header) != FIELDS:
            parser.error('output CSV has a different header')
        writer = csv.writer(file)
        if not header:
            writer.writerow(FIELDS)
            file.flush()

        rclpy.init()
        node = rclpy.create_node('check_lidar_sectors')
        try:
            for cells in args.cells:
                for bearing in bearings:
                    while True:
                        actual = read_distance(cells, bearing, args.rotate_car)
                        if actual is None:
                            break
                        results = list(capture(node, bearing, offsets, actual, args.scale))
                        if results[0][12]:
                            break
                        print('8초 동안 /scan 수신 없음. 드라이버를 확인하고 같은 자세에서 다시 입력하세요.')
                    if actual is None:
                        continue
                    for result in results:
                        writer.writerow((session, cells, bearing, *result))
                        file.flush()
                        offset, _, _, expected, raw, _, _, corrected, error, _, _, valid, total, _, hits, *_ = result
                        error_text = f'{error * 100:+.1f} cm' if error is not None else '—'
                        print(f'{bearing:+d}° {offset:+g}° | 기준 {expected:.3f} m'
                              f' | 원본 {raw} m | 보정 {corrected:.4f} m'
                              f' | 오차 {error_text} | 유효 {valid}/{total} | 범위 내 {hits}/{total}'
                              if corrected is not None else
                              f'{bearing:+d}° {offset:+g}° | 유효값 없음 ({valid}/{total})')
        except (EOFError, KeyboardInterrupt):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    print(f'저장 파일 {args.output}')


if __name__ == '__main__':
    main()
