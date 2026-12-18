
import cv2
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class RoadPublisher(Node):
    def __init__(self):
        super().__init__('road_publisher')

        self.bridge = CvBridge()

        self.cap = cv2.VideoCapture(
            '/home/gaeun/camera_ws/test_data/road_video.mp4'
        )

        if not self.cap.isOpened():
            raise RuntimeError('영상 파일을 열 수 없습니다.')

        fps = self.cap.get(cv2.CAP_PROP_FPS)

        if fps <= 0:
            fps = 30.0

        self.pub = self.create_publisher(
            Image, '/camera/image_raw', 10
        )

        self.timer = self.create_timer(
            1.0 / fps, self.publish_frame
        )

        self.get_logger().info(
            f'Road video publisher started: {fps:.1f} FPS'
        )

    def publish_frame(self):
        ret, frame = self.cap.read()

        if not ret:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ret, frame = self.cap.read()

            if not ret:
                return

        msg = self.bridge.cv2_to_imgmsg(
            frame, encoding='bgr8'
        )

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_optical_frame'

        self.pub.publish(msg)


def main():
    rclpy.init()
    node = RoadPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cap.release()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
