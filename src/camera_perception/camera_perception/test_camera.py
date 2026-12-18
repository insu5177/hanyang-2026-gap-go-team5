
import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class TestCamera(Node):
    def __init__(self):
        super().__init__('test_camera')

        self.publisher = self.create_publisher(
            Image, '/camera/image_raw', 10
        )

        self.bridge = CvBridge()
        self.timer = self.create_timer(0.1, self.publish_image)
        self.count = 0

    def publish_image(self):
        frame = np.zeros((480, 640, 3), dtype=np.uint8)

        x = 100 + (self.count * 5) % 440

        cv2.rectangle(
            frame, (x, 180), (x + 100, 280),
            (0, 255, 0), -1
        )

        cv2.putText(
            frame, 'Camera Perception Test',
            (80, 80), cv2.FONT_HERSHEY_SIMPLEX,
            0.8, (255, 255, 255), 2
        )

        msg = self.bridge.cv2_to_imgmsg(
            frame, encoding='bgr8'
        )

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_optical_frame'

        self.publisher.publish(msg)
        self.count += 1


def main(args=None):
    rclpy.init(args=args)
    node = TestCamera()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
