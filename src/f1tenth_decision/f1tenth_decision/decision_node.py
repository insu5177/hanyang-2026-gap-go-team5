#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from ackermann_msgs.msg import AckermannDriveStamped


class DecisionNode(Node):

    def __init__(self):
        super().__init__('decision_node')

        # ==================================
        # 1. Parameters
        # ==================================

        self.declare_parameter('mode', 'none')
        self.declare_parameter('command_timeout', 0.5)

        # ==================================
        # 2. Latest commands
        # ==================================

        self.wall_cmd = None
        self.gap_cmd = None
        self.pure_cmd = None
        self.lane_cmd = None

        self.wall_time = None
        self.gap_time = None
        self.pure_time = None
        self.lane_time = None

        # ==================================
        # 3. Subscribers
        # ==================================

        self.wall_sub = self.create_subscription(
            AckermannDriveStamped,
            '/wall_cmd',
            self.wall_callback,
            10
        )

        self.gap_sub = self.create_subscription(
            AckermannDriveStamped,
            '/gap_cmd',
            self.gap_callback,
            10
        )

        self.pure_sub = self.create_subscription(
            AckermannDriveStamped,
            '/pure_pursuit_cmd',
            self.pure_callback,
            10
        )

        self.lane_sub = self.create_subscription(
            AckermannDriveStamped, '/lane_cmd', self.lane_callback, 1
        )

        # ==================================
        # 4. Publisher
        # ==================================

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )

        # ==================================
        # 5. Decision timer
        # ==================================

        self.timer = self.create_timer(
            0.05,
            self.decision_callback
        )

        self.last_mode = None
        self.stop_sent = False

        self.get_logger().info(
            'Decision Node started. '
            'Modes: none, wall, gap, pure_pursuit, lane'
        )

    # ==================================
    # Wall Follow
    # ==================================

    def wall_callback(self, msg):

        self.wall_cmd = msg
        self.wall_time = self.get_clock().now()

    # ==================================
    # Gap Follow
    # ==================================

    def gap_callback(self, msg):

        self.gap_cmd = msg
        self.gap_time = self.get_clock().now()

    # ==================================
    # Pure Pursuit
    # ==================================

    def pure_callback(self, msg):

        self.pure_cmd = msg
        self.pure_time = self.get_clock().now()

    # ==================================
    # Stop
    # ==================================

    def lane_callback(self, msg):
        speed = msg.drive.speed
        angle = msg.drive.steering_angle
        if not (math.isfinite(speed) and speed >= 0.0 and math.isfinite(angle)):
            self.lane_cmd = self.lane_time = None
            return
        self.lane_cmd = msg
        self.lane_time = self.get_clock().now()

    def publish_stop(self):

        cmd = AckermannDriveStamped()

        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.speed = 0.0
        cmd.drive.steering_angle = 0.0

        self.drive_pub.publish(cmd)

    # ==================================
    # Check command freshness
    # ==================================

    def is_fresh(self, cmd, cmd_time, timeout):

        if cmd is None or cmd_time is None:
            return False

        age = (
            self.get_clock().now() - cmd_time
        ).nanoseconds / 1e9

        stamp = cmd.header.stamp
        sent = stamp.sec + stamp.nanosec * 1e-9
        stamp_age = self.get_clock().now().nanoseconds * 1e-9 - sent

        return (
            0.0 <= age <= timeout
            and sent > 0.0
            and -0.05 <= stamp_age <= min(timeout, 0.20)
        )

    # ==================================
    # Decision
    # ==================================

    def decision_callback(self):

        mode = self.get_parameter('mode').value
        timeout = self.get_parameter(
            'command_timeout'
        ).value

        if mode != self.last_mode:

            self.get_logger().info(
                f'Decision mode changed: {mode}'
            )

            self.last_mode = mode
            self.stop_sent = False

        # Select controller

        if mode == 'wall':

            selected_cmd = self.wall_cmd
            selected_time = self.wall_time

        elif mode == 'gap':

            selected_cmd = self.gap_cmd
            selected_time = self.gap_time

        elif mode == 'pure_pursuit':

            selected_cmd = self.pure_cmd
            selected_time = self.pure_time

        elif mode == 'lane':
            selected_cmd = self.lane_cmd
            selected_time = self.lane_time

        else:

            selected_cmd = None
            selected_time = None

        # Publish selected command

        if self.is_fresh(
            selected_cmd,
            selected_time,
            timeout
        ):

            self.drive_pub.publish(selected_cmd)
            self.stop_sent = False

        else:

            if not self.stop_sent:

                self.get_logger().warn(
                    'No fresh command. Publishing stop.'
                )

                self.stop_sent = True

            self.publish_stop()


def main(args=None):

    rclpy.init(args=args)

    node = DecisionNode()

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
