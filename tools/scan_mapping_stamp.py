#!/usr/bin/env python3
"""Publish a scan copy stamped with ROS receipt time for live mapping."""

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    rclpy.init()
    node = rclpy.create_node('scan_mapping_stamp')
    publisher = node.create_publisher(LaserScan, '/scan_mapping', qos_profile_sensor_data)

    def restamp(scan):
        scan.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(scan)

    node.create_subscription(LaserScan, '/scan', restamp, qos_profile_sensor_data)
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
