
from pathlib import Path

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class UndistortNode(Node):
    def __init__(self):
        super().__init__('undistort_node')

        self.bridge = CvBridge()

        path = (
            Path.home() /
            'camera_ws/calibration_output/calibration_result.npz'
        )

        if not path.exists():
            raise FileNotFoundError(
                f'Calibration file not found: {path}'
            )

        data = np.load(str(path))
        self.K = data['K']
        self.D = data['D']

        self.image_width = int(data['image_width'])
        self.image_height = int(data['image_height'])

        self.sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.callback,
            10
        )

        self.pub = self.create_publisher(
            Image,
            '/camera/image_rect',
            10
        )

        self.get_logger().info(
            'Undistortion node started'
        )

    def callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )

            h, w = frame.shape[:2]

            if (w, h) != (
                self.image_width,
                self.image_height
            ):
                self.get_logger().error(
                    'Image resolution differs from calibration'
                )
                return

            rectified = cv2.undistort(
                frame, self.K, self.D
            )

            output = self.bridge.cv2_to_imgmsg(
                rectified, encoding='bgr8'
            )
            output.header = msg.header
            self.pub.publish(output)

            cv2.imshow('Undistorted Camera', rectified)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(str(e))


def main(args=None):
    rclpy.init(args=args)
    node = UndistortNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
