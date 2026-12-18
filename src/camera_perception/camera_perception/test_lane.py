
import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class TestLane(Node):
    def __init__(self):
        super().__init__('test_lane')
        self.bridge = CvBridge()

        self.pub = self.create_publisher(
            Image, '/camera/bev/image_raw', 10
        )

        self.timer = self.create_timer(0.1, self.publish)

    def publish(self):
        # 간단한 BEV 형태의 도로 이미지
        frame = np.full(
            (480, 640, 3), (60, 60, 60),
            dtype=np.uint8
        )

        # 왼쪽 흰색 차선
        cv2.line(
            frame, (160, 0), (160, 479),
            (255, 255, 255), 8
        )

        # 오른쪽 노란색 차선
        cv2.line(
            frame, (480, 0), (480, 479),
            (0, 255, 255), 8
        )

        cv2.putText(
            frame, 'BEV Lane Test',
            (220, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8, (255, 255, 255), 2
        )

        msg = self.bridge.cv2_to_imgmsg(
            frame, encoding='bgr8'
        )
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_optical_frame'

        self.pub.publish(msg)


def main():
    rclpy.init()
    node = TestLane()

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
