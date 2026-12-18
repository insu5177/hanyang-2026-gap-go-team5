#!/usr/bin/env python3

from dataclasses import dataclass
import json
import math

import numpy as np
import rclpy

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import String


@dataclass(frozen=True)
class GapPlan:
    steer: float
    speed: float
    reason: str
    gap_angle: float | None = None
    clearance: float | None = None
    front_measured: int = 0
    front_zero: int = 0


class ReactiveFollowGap(Node):

    def __init__(self, **kwargs):
        super().__init__('reactive_node', **kwargs)
        startup_parameter = ParameterDescriptor(read_only=True)
        self.guarded_scan = self.declare_parameter('guarded_scan', False, startup_parameter).value
        if self.guarded_scan and any(self.resolve_topic_name(topic) != topic for topic in (
            '/gap_cmd', '/switch/gap_status',
        )):
            raise ValueError('Guarded Gap Follow outputs must not be remapped')

        # ==========================================
        # 1. ROS2 통신
        # ==========================================

        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.guarded_callback if self.guarded_scan else self.lidar_callback,
            qos_profile_sensor_data
        )

        self.drive_publisher = self.create_publisher(
            AckermannDriveStamped,
            '/gap_cmd',
            10
        )
        self.plan_status = self.create_publisher(String, '/switch/gap_status', 1) if self.guarded_scan else None
        self.last_guarded_stamp = None

        # ==========================================
        # 2. 차량 및 LiDAR 설정
        # 기존 완주 버전 유지
        # ==========================================

        self.max_steer = np.deg2rad(24.0)

        self.wheelbase = 0.3302
        if self.guarded_scan:
            self.wheelbase = self.declare_parameter('wheelbase', self.wheelbase, startup_parameter).value
            self.max_steer = self.declare_parameter('steering_max', .35, startup_parameter).value
            self.lidar_yaw = math.radians(self.declare_parameter('lidar_yaw_deg', 0., startup_parameter).value)
            rate = self.declare_parameter('steering_rate_deg_s', 100., startup_parameter).value
            self.steering_rate = math.radians(rate)
            self.sensor_timeout = self.declare_parameter('sensor_timeout', .30, startup_parameter).value
            timing = (self.steering_rate, self.sensor_timeout, self.wheelbase, self.max_steer)
            if (not all(math.isfinite(value) and value > 0 for value in timing)
                    or self.max_steer >= math.pi / 2 or not math.isfinite(self.lidar_yaw)):
                raise ValueError('Invalid guarded Gap Follow geometry or timing')
        # 단독 실행 기본값은 유지하고, 통합 launch는 뒤차축 기준 실측값을 전달한다.
        self.lidar_offset = self.declare_parameter('lidar_offset', 0.275, startup_parameter).value
        self.car_front = self.declare_parameter('car_front', 0.54, startup_parameter).value
        self.car_rear = self.declare_parameter('car_rear', 0.19, startup_parameter).value
        self.car_half_width = self.declare_parameter('car_half_width', 0.19, startup_parameter).value
        dimensions = (self.car_front, self.car_rear, self.car_half_width)
        if not all(np.isfinite(value) and value > 0.0 for value in dimensions):
            raise ValueError('Vehicle dimensions must be finite and positive in meters')
        if not 0.0 < self.lidar_offset < self.car_front:
            raise ValueError('LiDAR offset must lie between the rear axle and the front edge')

        self.lookahead = 2.4

        # ==========================================
        # 3. Gap Follow 설정
        # 기존 완주 버전 유지
        # ==========================================

        self.bubble_radius = self.declare_parameter('bubble_radius', 0.32, startup_parameter).value
        if not np.isfinite(self.bubble_radius) or self.bubble_radius <= 0.0:
            raise ValueError('Gap bubble radius must be finite and positive in meters')
        self.bubble_distance = 2.8
        self.max_range = 8.0

        # ==========================================
        # 4. 속도 설정 - 개선
        # ==========================================

        # 최고 속도
        self.max_speed = 0.85

        # 직전 속도 기억
        self.prev_speed = 0.0

        # 속도가 증가할 때 급격한 가속 방지
        # 감속 및 긴급 정지는 즉시 반영
        self.max_speed_rise_per_scan = 0.08

        # 기존 긴급 정지 거리 유지
        self.emergency_clearance = 0.40

        # Gap이 없고 안전거리도 부족할 때 정지
        self.no_gap_stop_distance = 0.80

        # ==========================================
        # 5. 조향 설정
        # 기존 완주 버전 유지
        # ==========================================

        self.prev_steer = 0.0
        self.prev_gap_angle = 0.0

        self.scan_count = 0

        self.steer_candidates = np.deg2rad(
            np.linspace(-24, 24, 25)
        )

        self.s_samples = np.linspace(
            0.0,
            self.lookahead,
            36
        )
        if self.guarded_scan:
            self.steer_candidates = np.linspace(-self.max_steer, self.max_steer, 25)
            self.s_samples = np.linspace(0., self.lookahead, math.ceil(self.lookahead / .025) + 1)

        self.get_logger().info(
            'Gap Follow: guarded scan planner' if self.guarded_scan else 'Gap Follow: original path planner'
        )

    # ==============================================
    # 6. 여러 장애물을 고려한 Gap 탐색
    # ==============================================

    def choose_gap_angle(
        self,
        ranges,
        angles,
        angle_increment,
        *,
        all_returns=False,
    ):

        free = ranges > 0.05

        close = np.flatnonzero(
            (ranges > 0.05)
            & (ranges < self.bubble_distance)
        )

        # Expand the union of bubbles without repeatedly writing overlapping slices.
        returns = close if all_returns else close[::2]
        spread = np.arctan2(self.bubble_radius, ranges[returns]) / angle_increment
        expansion = np.ceil(np.minimum(free.size, spread)).astype(int)
        boundaries = np.zeros(free.size + 1, dtype=np.int32)
        np.add.at(boundaries, np.maximum(0, returns - expansion), 1)
        np.add.at(boundaries, np.minimum(free.size, returns + expansion + 1), -1)
        free &= np.cumsum(boundaries[:-1]) == 0

        # 연속된 주행 가능 구간 탐색
        padded = np.r_[
            False,
            free,
            False
        ].astype(np.int8)

        edges = np.diff(padded)

        starts = np.flatnonzero(
            edges == 1
        )

        ends = np.flatnonzero(
            edges == -1
        )

        if len(starts) == 0:
            return 0.0, False

        scores = []
        centers = []

        # Gap별 점수 계산
        for a, b in zip(starts, ends):

            mid = (a + b - 1) // 2

            center_angle = float(
                angles[mid]
            )

            width = (
                (b - a) * angle_increment
            )

            depth = float(
                np.median(ranges[a:b])
            )

            score = (
                width
                + 0.035 * depth
                - 0.08 * abs(center_angle)
                - 0.10 * abs(
                    center_angle - self.prev_gap_angle
                )
            )

            scores.append(score)
            centers.append(center_angle)

        best = int(
            np.argmax(scores)
        )

        goal_angle = float(
            centers[best]
        )

        self.prev_gap_angle = goal_angle

        return goal_angle, True

    # ==============================================
    # 7. 차량 예상 궤적 충돌 검사
    # 기존 완주 버전 유지
    # ==============================================

    def evaluate_arcs(
        self,
        obs_x,
        obs_y,
        gap_angle,
        *,
        candidates=None,
    ):

        steer = self.steer_candidates if candidates is None else candidates
        s = self.s_samples

        # 차량 곡률 계산
        curvature = (
            np.tan(steer)
            / self.wheelbase
        )

        # 예상 진행 방향
        heading = (
            curvature[:, None]
            * s[None, :]
        )

        # 예상 주행 궤적
        path_x = np.broadcast_to(
            s[None, :],
            heading.shape
        ).copy()

        path_y = np.zeros_like(path_x)

        nonzero = (
            np.abs(curvature) > 1e-5
        )

        path_x[nonzero] = (
            np.sin(heading[nonzero])
            / curvature[nonzero, None]
        )

        path_y[nonzero] = (
            (1.0 - np.cos(heading[nonzero]))
            / curvature[nonzero, None]
        )

        # 장애물 충돌 검사
        if obs_x.size:

            dx = (
                obs_x[None, None, :]
                - path_x[:, :, None]
            )

            dy = (
                obs_y[None, None, :]
                - path_y[:, :, None]
            )

            c = np.cos(heading)[
                :, :, None
            ]

            sn = np.sin(heading)[
                :, :, None
            ]

            longitudinal = (
                dx * c + dy * sn
            )

            lateral = (
                -dx * sn + dy * c
            )

            collision = (
                (longitudinal >= -self.car_rear)
                & (longitudinal <= self.car_front)
                & (np.abs(lateral) <= self.car_half_width)
            )

            hit = np.any(
                collision,
                axis=2
            )

            first_index = np.where(
                hit.any(axis=1),
                hit.argmax(axis=1),
                len(s) - 1
            )

            clearance = s[first_index]

        else:

            clearance = np.full(
                steer.shape,
                self.lookahead
            )

        # Gap 목표 방향 비교
        aim_index = int(
            np.argmin(
                np.abs(s - 1.0)
            )
        )

        bearing = np.arctan2(
            path_y[:, aim_index],
            path_x[:, aim_index]
        )

        bearing_error = np.abs(
            np.arctan2(
                np.sin(bearing - gap_angle),
                np.cos(bearing - gap_angle)
            )
        )

        # 안전한 조향 후보 선택
        max_clearance = float(
            np.max(clearance)
        )

        clearance_limit = max(
            0.55,
            max_clearance - 0.30
        )

        safe_mask = (
            clearance >= clearance_limit
        )

        if not np.any(safe_mask):

            safe_mask = (
                clearance == max_clearance
            )

        # 완주 성공한 버전의 점수 계산 유지
        scores = (
            0.8 * (
                clearance / self.lookahead
            )

            - 2.0 * bearing_error

            - 0.25 * (
                np.abs(steer) / self.max_steer
            )

            - 0.08 * (
                np.abs(steer - self.prev_steer)
                / self.max_steer
            )
        )

        scores[~safe_mask] = -np.inf

        best = int(
            np.argmax(scores)
        )

        return (
            float(steer[best]),
            clearance
        )

    # ==============================================
    # 8. 속도 결정 - 핵심 개선 부분
    # ==============================================

    def get_speed(
        self,
        safe_distance,
        steering
    ):

        # 실제 충돌 위험이 큰 경우 정지
        if safe_distance < self.emergency_clearance:
            return 0.0

        # ==========================================
        # 개선 1: 거리별 속도 연속 조절
        # ==========================================

        # 기존에는 거리 구간마다
        # 0.22, 0.30, 0.42, 0.75로 급격하게 변경
        #
        # 이번에는 선형 보간으로
        # 장애물 접근 시 자연스럽게 감속

        speed_by_distance = float(np.interp(
            safe_distance,

            [
                0.40,
                0.75,
                1.15,
                1.55,
                2.40
            ],

            [
                0.22,
                0.34,
                0.48,
                0.68,
                0.85
            ]
        ))

        # ==========================================
        # 개선 2: 조향각별 속도 연속 조절
        # ==========================================

        angle_deg = abs(
            float(np.rad2deg(steering))
        )

        speed_by_steer = float(np.interp(
            angle_deg,

            [
                0.0,
                10.0,
                18.0,
                24.0
            ],

            [
                0.85,
                0.78,
                0.62,
                0.48
            ]
        ))

        # ==========================================
        # 거리와 조향각 중 더 보수적인 속도 선택
        # ==========================================

        return max(
            0.0,
            min(
                self.max_speed,
                speed_by_distance,
                speed_by_steer
            )
        )

    # ==============================================
    # 9. 차량 제어 명령 발행
    # ==============================================

    def publish_drive(
        self,
        steering,
        speed,
        *,
        stamp=None,
    ):

        msg = AckermannDriveStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg() if stamp is None else stamp
        )

        msg.header.frame_id = 'base_link'

        msg.drive.steering_angle = float(
            steering
        )

        msg.drive.speed = float(
            speed
        )

        self.drive_publisher.publish(msg)

    def guarded_plan(self, scan, dt):
        ranges = np.asarray(scan.ranges, dtype=float)
        step = abs(scan.angle_increment)
        minimum = max(.05, scan.range_min)
        last_angle = scan.angle_min + max(0, ranges.size - 1) * scan.angle_increment
        geometry = (scan.angle_min, scan.angle_max, step, scan.range_min, scan.range_max)
        if (ranges.size < 10 or not all(map(math.isfinite, geometry)) or step <= 0
                or step * (ranges.size - 1) > math.tau + 1e-6 or scan.range_min < 0
                or scan.range_max <= minimum or abs(last_angle - scan.angle_max) > step / 2 + 1e-6):
            return GapPlan(self.prev_steer, 0., 'INVALID_SCAN')

        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment + self.lidar_yaw
        angles = (angles + math.pi) % math.tau - math.pi
        measured = np.isfinite(ranges) & (ranges >= minimum) & (ranges <= scan.range_max)
        front = np.flatnonzero(np.abs(angles) <= math.pi / 2)
        front = front[np.argsort(angles[front])]
        front_measured = int(measured[front].sum())
        front_zero = int((ranges[front] == 0.).sum())
        # Gap scoring uses measured beams only. Zeros and other unknowns split gaps.
        front_ranges = np.where(measured[front], np.minimum(ranges[front], self.max_range), 0.)
        gap, found = self.choose_gap_angle(front_ranges, angles[front], step, all_returns=True)
        if not found:
            return GapPlan(self.prev_steer, 0., 'NO_MEASURED_GAP', front_measured=front_measured,
                           front_zero=front_zero)

        corner = math.hypot(max(self.car_front, self.car_rear), self.car_half_width)
        near = measured & (ranges <= self.lookahead + corner + abs(self.lidar_offset))
        distances, bearings = ranges[near], angles[near]
        x = distances * np.cos(bearings) + self.lidar_offset
        y = distances * np.sin(bearings)
        # Check reachable steering angles themselves, including rate-limit endpoints.
        shift = self.steering_rate * min(.05, max(0., dt))
        low = max(-self.max_steer, self.prev_steer - shift)
        high = min(self.max_steer, self.prev_steer + shift)
        base = self.steer_candidates
        candidates = np.unique(np.r_[base[(base >= low) & (base <= high)], low, high, self.prev_steer])
        steer, clearances = self.evaluate_arcs(x, y, gap, candidates=candidates)
        clearance = float(clearances[np.searchsorted(candidates, steer)])
        speed = min(self.get_speed(clearance, steer), self.prev_speed + self.max_speed_rise_per_scan)
        reason = 'CANDIDATE' if speed > 0 else 'ARC_BLOCKED'
        return GapPlan(steer, speed, reason, gap, clearance, front_measured, front_zero)

    def guarded_callback(self, scan):
        header = scan.header.stamp
        stamp = header.sec * 10**9 + header.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= 0 or age < -.05 or age > self.sensor_timeout:
            return
        dt = .05 if self.last_guarded_stamp is None else (stamp - self.last_guarded_stamp) / 1e9
        if dt <= 0:
            return
        if dt > self.sensor_timeout:
            self.prev_speed = 0.
            self.prev_gap_angle = self.prev_steer
        self.last_guarded_stamp = stamp
        plan = self.guarded_plan(scan, dt)
        self.prev_speed, self.prev_steer = plan.speed, plan.steer
        self.publish_drive(plan.steer, plan.speed, stamp=header)
        self.plan_status.publish(String(data=json.dumps({
            'scan_stamp_ns': stamp, 'reason': plan.reason, 'speed': plan.speed,
            'gap_deg': None if plan.gap_angle is None else math.degrees(plan.gap_angle),
            'steering_deg': math.degrees(plan.steer), 'clearance_m': plan.clearance,
            'front_measured': plan.front_measured, 'front_zero': plan.front_zero,
        }, allow_nan=False)))

    # ==============================================
    # 10. LiDAR Callback
    # ==============================================

    def lidar_callback(self, scan):

        if (
            len(scan.ranges) == 0
            or scan.angle_increment <= 0.0
        ):

            self.prev_speed = 0.0
            self.publish_drive(0.0, 0.0)
            return

        # ==========================================
        # LiDAR 데이터 처리
        # ==========================================

        full_ranges = np.asarray(
            scan.ranges,
            dtype=float
        )

        all_angles = (
            scan.angle_min
            + np.arange(len(full_ranges))
            * scan.angle_increment
        )

        # 전방 180도 사용
        in_front = (
            np.abs(all_angles)
            <= np.deg2rad(90.0)
        )

        raw = full_ranges[in_front]
        angles = all_angles[in_front]

        if raw.size == 0:

            self.prev_speed = 0.0
            self.publish_drive(0.0, 0.0)
            return

        min_valid = max(
            float(scan.range_min),
            0.05
        )

        # LiDAR 이상값 처리
        gap_ranges = np.where(
            np.isposinf(raw),
            self.max_range,
            raw
        )

        gap_ranges = np.nan_to_num(
            gap_ranges,
            nan=0.0,
            neginf=0.0,
            posinf=self.max_range
        )

        gap_ranges = np.where(
            gap_ranges >= min_valid,
            gap_ranges,
            0.0
        )

        gap_ranges = np.minimum(
            gap_ranges,
            self.max_range
        )

        # Fill isolated missing beams for gap selection using measured neighbors.
        # Keep raw ranges for obstacle checks and exclude synthetic infinity values.
        measured_neighbors = np.isfinite(raw) & (raw >= min_valid)
        left, center, right = gap_ranges[:-2], gap_ranges[1:-1], gap_ranges[2:]
        fill = (
            (center == 0.0)
            & measured_neighbors[:-2]
            & measured_neighbors[2:]
        )
        indices = np.flatnonzero(fill)
        agreeing = indices[np.abs(raw[indices] - raw[indices + 2]) <= 0.20]
        center[agreeing] = np.minimum(left[agreeing], right[agreeing])

        if not np.any(gap_ranges > 0.0):

            self.prev_speed = 0.0
            self.publish_drive(0.0, 0.0)
            return

        # ==========================================
        # Gap 목표 방향 탐색
        # ==========================================

        gap_goal, gap_exists = (
            self.choose_gap_angle(
                gap_ranges,
                angles,
                scan.angle_increment
            )
        )

        # ==========================================
        # 장애물 좌표 계산
        # ==========================================

        valid = (
            np.isfinite(raw)
            & (raw >= min_valid)
            & (raw < self.lookahead + 1.0)
        )

        measured = raw[valid]

        obstacle_angles = angles[valid]

        obs_x = (
            measured * np.cos(obstacle_angles)
            + self.lidar_offset
        )

        obs_y = (
            measured * np.sin(obstacle_angles)
        )

        # 계산량 감소
        obs_x = obs_x[::2]
        obs_y = obs_y[::2]

        # ==========================================
        # 예상 궤적별 충돌 검사
        # ==========================================

        steering, clearance_options = (
            self.evaluate_arcs(
                obs_x,
                obs_y,
                gap_goal
            )
        )

        # ==========================================
        # 급격한 조향 변화 제한
        # ==========================================

        steering = float(np.clip(
            steering,
            self.prev_steer - 0.10,
            self.prev_steer + 0.10
        ))

        steering = float(np.clip(
            steering,
            -self.max_steer,
            self.max_steer
        ))

        actual_idx = int(
            np.argmin(
                np.abs(
                    self.steer_candidates - steering
                )
            )
        )

        clearance = float(
            clearance_options[actual_idx]
        )

        # ==========================================
        # 개선: 불필요한 Creep 속도 제한 제거
        # ==========================================

        # 완주했던 버전의 정지 조건 유지
        if (
            not gap_exists
            and clearance < self.no_gap_stop_distance
        ):

            speed = 0.0

        else:

            # Gap이 잠깐 없어도
            # 예상 진행 경로가 안전하다면 정상 속도 사용
            speed = self.get_speed(
                clearance,
                steering
            )

        # ==========================================
        # 개선: 부드러운 가속
        # ==========================================

        # 속도가 증가할 때만 변화량 제한
        # 위험 상황에서 감속은 즉시 적용
        if speed > self.prev_speed:

            speed = min(
                speed,
                self.prev_speed
                + self.max_speed_rise_per_scan
            )

        self.prev_speed = float(speed)

        self.prev_steer = steering

        # ==========================================
        # 자동차 주행
        # ==========================================

        self.publish_drive(
            steering,
            speed
        )

        # ==========================================
        # 디버깅 로그
        # ==========================================

        self.scan_count += 1

        if self.scan_count % 40 == 0:

            self.get_logger().info(
                f'gap={np.rad2deg(gap_goal):+.0f} deg, '
                f'found={gap_exists}, '
                f'steer={np.rad2deg(steering):+.0f} deg, '
                f'clear={clearance:.2f} m, '
                f'speed={speed:.2f} m/s'
            )


# ==============================================
# Main
# ==============================================

def main(args=None):

    rclpy.init(args=args)

    node = ReactiveFollowGap()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':

    main()
