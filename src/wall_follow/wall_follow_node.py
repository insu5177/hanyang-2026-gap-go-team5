#!/usr/bin/env python3

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rclpy
import numpy as np


class WallFollow(Node):

    def __init__(self):
        super().__init__('wall_follow_node')

        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.drive_publisher = self.create_publisher(
            AckermannDriveStamped,
            '/wall_cmd',
            10
        )

        self.odom_subscriber = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.ego_odom_subscriber = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        # 기본 PID 유지
        self.kp = 0.8
        self.ki = 0.0
        self.kd = 0.005

        self.integral = 0.0
        self.prev_error = 0.0
        self.error = 0.0
        self.prev_time = None

        self.angle_min = 0.0
        self.angle_max = 0.0
        self.angle_increment = 0.0
        self.range_min = 0.0
        self.range_max = 30.0

        self.desired_distance = 0.8
        self.lookahead_distance = 1.0

        self.max_steering_angle = np.deg2rad(24.0)
        self.integral_limit = 2.0
        self.derivative_limit = 5.0

        self.front_distance = self.range_max
        self.corner_front_distance = 2.5

        # 기존 구덩이 감지
        self.side_opening = False
        self._last_side_opening = False

        # 좌회전 관련 변수
        self.passed_gap = False
        self.first_gap_seen_at = None

        self.left_turn_ready = False
        self.left_turn_count = 0

        self.turn_rearm_count = 0
        self.turn_cooldown_until = 0.0

        self.mode = 'NORMAL'

        self.yaw = None
        self.turn_yaw_start = None
        self.turn_started_at = None
        self.turn_recover_frames = 0

        self.turn_failed = False
        self.last_status_time = -100.0

        # 좌회전 설정: V6와 동일
        self.left_turn_steer = np.deg2rad(24.0)
        self.left_turn_speed = 0.50

        self.turn_target_yaw = np.deg2rad(60.0)
        self.turn_arc_max_seconds = 1.6
        self.turn_timeout = 2.0

        self.get_logger().info(
            'RUNNING MINIMAL_GAP_LEFT_FIX_V7_TRIGGER'
        )

    def odom_callback(self, msg):

        q = msg.pose.pose.orientation

        self.yaw = float(np.arctan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        ))

    def get_range(self, range_data, angle):

        if self.angle_increment <= 0.0 or len(range_data) == 0:
            return self.range_max

        if angle < self.angle_min or angle > self.angle_max:
            return self.range_max

        index = int(round(
            (angle - self.angle_min) / self.angle_increment
        ))

        index = int(np.clip(
            index, 0, len(range_data) - 1
        ))

        measured = float(range_data[index])

        if (
            not np.isfinite(measured)
            or measured <= self.range_min
            or measured >= self.range_max
        ):

            near = np.asarray(
                range_data[
                    max(0, index - 2):
                    min(len(range_data), index + 3)
                ],
                dtype=float
            )

            valid = near[
                np.isfinite(near)
                & (near > self.range_min)
                & (near < self.range_max)
            ]

            measured = (
                float(np.median(valid))
                if valid.size
                else self.range_max
            )

        return float(np.clip(
            measured,
            self.range_min,
            self.range_max
        ))

    def reset_pid(self):

        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = None

    def get_error(self, range_data, dist):

        # 기존 구덩이 통과 수식 유지
        angle_a = np.deg2rad(45.0)
        angle_b = np.deg2rad(90.0)

        theta = angle_b - angle_a

        a = self.get_range(range_data, angle_a)
        b = self.get_range(range_data, angle_b)

        right_a = self.get_range(
            range_data, np.deg2rad(-45.0)
        )

        right_b = self.get_range(
            range_data, np.deg2rad(-90.0)
        )

        front = self.get_range(range_data, 0.0)

        left_open = (
            (a > 2.0 and a > 1.5 * b)
            or b > 1.5
        )

        right_open = (
            (right_a > 2.0 and right_a > 1.5 * right_b)
            or right_b > 1.5
        )

        self.side_opening = (
            front > 3.0
            and left_open
            and right_open
        )

        # 구덩이 진입 및 탈출 로그
        if self.side_opening != self._last_side_opening:

            label = (
                'GAP ENTER'
                if self.side_opening
                else 'GAP EXIT'
            )

            self.get_logger().info(
                f'{label}: '
                f'L45={a:.2f}, '
                f'L90={b:.2f}, '
                f'R45={right_a:.2f}, '
                f'R90={right_b:.2f}, '
                f'front={front:.2f}'
            )

            # V7 수정:
            # GAP EXIT를 기다리지 않고
            # GAP ENTER부터 좌회전 감지를 준비
            if self.side_opening and not self.passed_gap:

                self.passed_gap = True

                self.first_gap_seen_at = (
                    self.get_clock().now().nanoseconds * 1e-9
                )

                self.left_turn_ready = True

            self._last_side_opening = self.side_opening

        # 구덩이에서는 직진
        if self.side_opening:

            self.integral = 0.0
            self.prev_error = 0.0

            return 0.0

        # 기본 Wall Follow
        alpha = np.arctan2(
            a * np.cos(theta) - b,
            a * np.sin(theta)
        )

        current_distance = b * np.cos(alpha)

        future_distance = (
            current_distance
            + self.lookahead_distance * np.sin(alpha)
        )

        return float(
            future_distance - dist
        )

    def publish_drive(self, angle, velocity):

        cmd = AckermannDriveStamped()

        cmd.header.stamp = (
            self.get_clock().now().to_msg()
        )

        cmd.header.frame_id = 'base_link'

        cmd.drive.steering_angle = float(np.clip(
            angle,
            -self.max_steering_angle,
            self.max_steering_angle
        ))

        cmd.drive.speed = float(velocity)

        self.drive_publisher.publish(cmd)

    def pid_control(self, error, velocity):

        now = self.get_clock().now()

        if self.prev_time is None:

            dt = 0.0
            derivative = 0.0

        else:

            dt = (
                now - self.prev_time
            ).nanoseconds * 1e-9

            derivative = (
                (error - self.prev_error) / dt
                if dt > 1e-6
                else 0.0
            )

            derivative = float(np.clip(
                derivative,
                -self.derivative_limit,
                self.derivative_limit
            ))

        if dt > 0.0:

            self.integral = float(np.clip(
                self.integral + error * dt,
                -self.integral_limit,
                self.integral_limit
            ))

        angle = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        self.error = error
        self.prev_error = error
        self.prev_time = now

        self.publish_drive(angle, velocity)

    def finish_left_turn(self, now, reason):

        self.mode = 'NORMAL'

        self.turn_started_at = None
        self.turn_yaw_start = None
        self.turn_recover_frames = 0

        self.turn_cooldown_until = now + 2.0

        self.left_turn_ready = False
        self.turn_rearm_count = 0
        self.left_turn_count = 0

        self.reset_pid()

        self.get_logger().info(
            f'LEFT TURN END ({reason}) -> NORMAL'
        )

    def scan_callback(self, msg):

        self.angle_min = float(msg.angle_min)
        self.angle_max = float(msg.angle_max)
        self.angle_increment = float(msg.angle_increment)
        self.range_min = float(msg.range_min)
        self.range_max = float(msg.range_max)

        if not msg.ranges:

            self.publish_drive(0.0, 0.0)
            return

        now = (
            self.get_clock().now().nanoseconds * 1e-9
        )

        ranges = msg.ranges

        front = self.get_range(ranges, 0.0)

        left45 = self.get_range(
            ranges, np.deg2rad(45.0)
        )

        left85 = self.get_range(
            ranges, np.deg2rad(85.0)
        )

        right85 = self.get_range(
            ranges, np.deg2rad(-85.0)
        )

        front_angles = np.deg2rad([
            -10.0, -5.0, 0.0, 5.0, 10.0
        ])

        self.front_distance = float(np.median([
            self.get_range(ranges, angle)
            for angle in front_angles
        ]))

        if self.turn_failed:

            self.publish_drive(0.0, 0.0)
            return

        # =====================================
        # 1. 좌회전 진행
        # =====================================

        if self.mode == 'TURN_LEFT':

            elapsed = now - self.turn_started_at
            yaw_delta = None

            if (
                self.turn_yaw_start is not None
                and self.yaw is not None
            ):

                yaw_delta = np.arctan2(
                    np.sin(self.yaw - self.turn_yaw_start),
                    np.cos(self.yaw - self.turn_yaw_start)
                )

            yaw_done = (
                yaw_delta is not None
                and yaw_delta >= self.turn_target_yaw
            )

            short_arc_done = (
                elapsed >= self.turn_arc_max_seconds
            )

            if yaw_done or short_arc_done:

                if yaw_done:

                    reason = (
                        f'yaw={np.rad2deg(yaw_delta):.1f}deg'
                    )

                else:

                    reason = (
                        f'short-arc timer={elapsed:.2f}s '
                        f'(yaw not confirmed)'
                    )

                self.finish_left_turn(now, reason)

            elif self.front_distance < 0.35:

                self.turn_failed = True

                self.get_logger().error(
                    'LEFT TURN FRONT TOO CLOSE: STOP'
                )

                self.publish_drive(0.0, 0.0)
                return

            else:

                self.publish_drive(
                    self.left_turn_steer,
                    self.left_turn_speed
                )

                return

        # =====================================
        # 2. 기존 구덩이 + Wall Follow
        # =====================================

        error = self.get_error(
            ranges,
            self.desired_distance
        )

        # =====================================
        # 3. 두 번째 좌회전 재활성화
        # =====================================

        if (
            self.passed_gap
            and not self.left_turn_ready
            and now >= self.turn_cooldown_until
        ):

            if (
                left85 < 1.6
                and right85 < 1.8
            ):

                self.turn_rearm_count += 1

            else:

                self.turn_rearm_count = 0

            if self.turn_rearm_count >= 8:

                self.left_turn_ready = True
                self.turn_rearm_count = 0

                self.get_logger().info(
                    'LEFT TURN REARMED'
                )

        # =====================================
        # 4. 좌회전 감지 - V7 핵심 수정
        # =====================================

        # 양쪽 홈을 통과한 직후
        # 왼쪽이 크게 열려 있는 상황
        early_opening = (
            left85 > 7.0
            and 1.5 <= right85 < 4.6
            and left45 > 2.5
        )

        # 오른쪽 벽이 다시 가까워진 상황
        late_opening = (
            left85 > 3.0
            and 0.3 < right85 < 1.5
            and left45 > 1.2
        )

        left_turn_candidate = (
            self.passed_gap
            and self.left_turn_ready
            and now >= self.turn_cooldown_until
            and self.first_gap_seen_at is not None
            and now - self.first_gap_seen_at >= 0.35
            and front > 2.5
            and (early_opening or late_opening)
        )

        if left_turn_candidate:

            self.left_turn_count += 1

        else:

            self.left_turn_count = 0

        # 4회 연속 감지하면 좌회전 시작
        if self.left_turn_count >= 4:

            self.mode = 'TURN_LEFT'

            self.turn_started_at = now
            self.turn_yaw_start = self.yaw

            self.turn_recover_frames = 0
            self.left_turn_count = 0

            self.reset_pid()

            self.get_logger().info(
                f'LEFT TURN START: '
                f'front={front:.2f}, '
                f'L45={left45:.2f}, '
                f'L85={left85:.2f}, '
                f'R85={right85:.2f}'
            )

            self.publish_drive(
                self.left_turn_steer,
                self.left_turn_speed
            )

            return

        # =====================================
        # 5. 기존 속도 제어
        # =====================================

        abs_error = abs(error)

        if self.side_opening:

            velocity = 0.8

        elif self.front_distance < self.corner_front_distance:

            velocity = 0.8

        elif abs_error < 0.1:

            velocity = 1.8

        elif abs_error < 0.3:

            velocity = 1.4

        else:

            velocity = 1.0

        self.pid_control(error, velocity)

        # =====================================
        # 6. 상태 로그
        # =====================================

        if now - self.last_status_time >= 1.0:

            self.get_logger().info(
                f'STATE={self.mode} '
                f'GAP={self.side_opening} '
                f'armed={self.left_turn_ready} '
                f'candidate={left_turn_candidate} '
                f'front={front:.2f} '
                f'L45={left45:.2f} '
                f'L85={left85:.2f} '
                f'R85={right85:.2f}'
            )

            self.last_status_time = now


def main(args=None):

    rclpy.init(args=args)

    node = WallFollow()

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
