"""Synthetic LiDAR scan publisher for FTG bench testing only.

Hardcoded /scan_test; never sends real hardware commands.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanTestPublisher(Node):
    def __init__(self):
        super().__init__('scan_test_publisher')
        self.publisher = self.create_publisher(
            LaserScan, '/scan_test', qos_profile_sensor_data
        )
        self.case_index = 0
        self.timer = self.create_timer(1.0, self.publish_scan)
        self.get_logger().info('Synthetic /scan_test only; does not use the LiDAR')

    def publish_scan(self):
        # 271 rays from -135 to +135 degrees, including the forward direction.
        angles = [math.radians(i - 135) for i in range(271)]
        ranges = [5.0] * len(angles)
        names = ('clear', 'left obstacle', 'right obstacle', 'front obstacle')
        scenario = self.case_index % len(names)
        if scenario == 1:
            ranges = [1.0 if abs(a - math.radians(25.0)) < math.radians(4)
                      else r for a, r in zip(angles, ranges)]
        elif scenario == 2:
            ranges = [1.0 if abs(a + math.radians(25.0)) < math.radians(4)
                      else r for a, r in zip(angles, ranges)]
        elif scenario == 3:
            ranges = [0.4 if abs(a) < math.radians(4)
                      else r for a, r in zip(angles, ranges)]

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser_frame'
        scan.angle_min = -math.radians(135.0)
        scan.angle_max = math.radians(135.0)
        scan.angle_increment = math.radians(1.0)
        scan.time_increment = 0.0
        scan.scan_time = 1.0
        scan.range_min = 0.05
        scan.range_max = 10.0
        scan.ranges = ranges
        self.publisher.publish(scan)
        self.get_logger().info('Published synthetic case: ' + names[scenario])
        self.case_index += 1


def main(args=None):
    rclpy.init(args=args)
    node = ScanTestPublisher()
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
