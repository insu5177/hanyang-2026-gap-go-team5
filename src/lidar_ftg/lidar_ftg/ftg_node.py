"""ROS 2 FTG recommendation node with configurable topics and watchdog.

Defaults: /scan_test -> /lidar_cmd_test (synthetic test mode).
For real sensor input, choose /scan and a separate recommendation topic.
Direct /drive publishing is forbidden. Not a complete safety controller.
"""

import math
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from lidar_ftg.ftg_core import follow_gap
from lidar_ftg.topic_guard import validate_topics


class FtgTestNode(Node):
    # Synthetic scans arrive once per second, so the timeout must be > 1s.
    SCAN_TIMEOUT_S = 1.5
    WATCHDOG_PERIOD_S = 0.2

    def __init__(self):
        super().__init__('ftg_test_node')
        scan_topic = self.declare_parameter('scan_topic', '/scan_test').value
        command_topic = self.declare_parameter(
            'command_topic', '/lidar_cmd_test'
        ).value
        self.near_speed = self.declare_parameter('near_speed', 0.15).value
        self.far_speed = self.declare_parameter('far_speed', 0.30).value
        if not (0 <= self.near_speed <= self.far_speed and math.isfinite(self.far_speed)):
            raise ValueError('Expected finite speeds with 0 <= near_speed <= far_speed')
        # Validate user parameters before creating any ROS endpoints.
        scan_topic, command_topic = validate_topics(scan_topic, command_topic)
        self.publisher = self.create_publisher(
            AckermannDriveStamped, command_topic, 10
        )
        self.subscription = self.create_subscription(
            LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data
        )
        # Re-check the RESOLVED topic names after ROS remapping is applied.
        self.scan_topic, self.command_topic = validate_topics(
            self.subscription.topic_name, self.publisher.topic_name
        )
        self.last_scan_monotonic = None
        self.was_stale = False
        self.watchdog_timer = self.create_timer(
            self.WATCHDOG_PERIOD_S, self.check_scan_timeout
        )
        self.get_logger().info(
            'FTG recommendations: %s -> %s (never /drive); '
            'scan watchdog enabled' % (self.scan_topic, self.command_topic)
        )

    def publish_command(self, speed, angle):
        message = AckermannDriveStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.drive.speed = float(speed)
        message.drive.steering_angle = float(angle)
        self.publisher.publish(message)

    def on_scan(self, scan):
        # A fresh message has arrived. Track local monotonic time: not ROS/sim time.
        self.last_scan_monotonic = time.monotonic()
        if self.was_stale:
            self.get_logger().info('Fresh %s received' % (self.scan_topic,))
            self.was_stale = False
        try:
            speed, angle = follow_gap(
                scan.ranges,
                float(scan.angle_min),
                float(scan.angle_increment),
                float(scan.range_min),
                float(scan.range_max),
                near_speed=self.near_speed, far_speed=self.far_speed,
            )
            if not (math.isfinite(speed) and math.isfinite(angle)):
                speed, angle = 0.0, 0.0
        except (ValueError, TypeError, OverflowError, IndexError) as exc:
            self.get_logger().error('Invalid scan: %s' % (exc,))
            speed, angle = 0.0, 0.0
        self.publish_command(speed, angle)

    def check_scan_timeout(self):
        stale = (
            self.last_scan_monotonic is None
            or time.monotonic() - self.last_scan_monotonic > self.SCAN_TIMEOUT_S
        )
        if stale:
            if not self.was_stale:
                self.get_logger().warning(
                    'No recent %s: publishing STOP to %s' % (
                        self.scan_topic, self.command_topic
                    )
                )
                self.was_stale = True
            # Repeated zero-speed commands give downstream consumers a fresh stop.
            self.publish_command(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FtgTestNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
