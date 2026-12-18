import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, String

from .corner_target import CornerTargetTransition, STEERING_PATH_MODES


class LaneFollowing(Node):
    def __init__(self):
        super().__init__('lane_following')

        self.declare_parameter('image_width', 960)
        self.declare_parameter('target_y', 350.0)
        self.declare_parameter('kp', 1.0)
        self.declare_parameter('timeout', 0.5)
        self.target_transition = (
            CornerTargetTransition() if self.declare_parameter('corner_profile', False).value
            else None
        )

        self.width = float(self.get_parameter('image_width').value)
        self.target_y = float(self.get_parameter('target_y').value)
        self.kp = float(self.get_parameter('kp').value)
        self.timeout = float(self.get_parameter('timeout').value)

        self.last_waypoints = None
        self.last_update = float('-inf')
        self.lane_status = 'NO_LANE'

        self.create_subscription(
            Float32MultiArray,
            '/camera/lane/waypoints_px',
            self.waypoint_callback,
            10
        )

        self.create_subscription(
            String,
            '/camera/lane/status',
            self.status_callback,
            10
        )

        # -1: 왼쪽, 0: 직진, +1: 오른쪽
        # 실제 차량 조향 명령이 아닌 계산 결과
        self.steering_pub = self.create_publisher(
            Float32,
            '/camera/lane/steering_normalized',
            10
        )

        self.state_pub = self.create_publisher(
            String,
            '/camera/lane/following_status',
            10
        )

        self.create_timer(0.1, self.control_callback)

        self.get_logger().info('Lane Following started')

    def waypoint_callback(self, msg):
        data = list(msg.data)

        if len(data) < 2 or len(data) % 2:
            self.last_waypoints = None
            self.last_update = float('-inf')
            return

        points = list(zip(data[0::2], data[1::2]))

        if not all(
            math.isfinite(x) and math.isfinite(y)
            for x, y in points
        ):
            self.last_waypoints = None
            self.last_update = float('-inf')
            return

        self.last_waypoints = points
        self.last_update = time.monotonic()

    def status_callback(self, msg):
        self.lane_status = msg.data.split('|')[0].strip()

    def control_callback(self):
        fresh = (
            time.monotonic() - self.last_update <= self.timeout
        )

        valid = (
            fresh
            and self.last_waypoints is not None
            and self.lane_status in STEERING_PATH_MODES
        )

        if not valid:
            if self.target_transition is not None:
                self.target_transition.reset()
            self.state_pub.publish(
                String(data='INVALID_PATH')
            )
            return

        target_x, target_y = min(
            self.last_waypoints,
            key=lambda p: abs(p[1] - self.target_y)
        )

        if self.target_transition is not None:
            target_x = self.target_transition.update(target_x, self.lane_status, time.monotonic())
        image_center = self.width / 2.0

        error = (target_x - image_center) / image_center

        steering = max(
            -1.0,
            min(1.0, self.kp * error)
        )

        self.steering_pub.publish(
            Float32(data=float(steering))
        )

        self.state_pub.publish(
            String(data='VALID_PATH')
        )


def main(args=None):
    rclpy.init(args=args)
    node = LaneFollowing()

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
