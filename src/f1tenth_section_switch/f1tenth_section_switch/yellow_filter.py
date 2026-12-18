"""HSV filtering, or untouched floor context for staged yellow recovery."""

import cv2
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from .ros_runtime import run_node
from .ros_topics import (
    BEV_IMAGE, CAMERA_COMMAND, DRIVE, PREVIEW, YELLOW_BEV_IMAGE, fixed_publisher, resolve_inputs,
)


def keep_yellow(frame, preserve_dim=False):
    # Recovery needs unmodified floor context for local contrast and V20 pixels.
    if preserve_dim:
        return frame.copy()
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(
        hsv, (15, 90, 25), (50, 255, 255)
    )
    return cv2.bitwise_and(frame, frame, mask=mask)


class YellowLaneFilter(Node):
    def __init__(self, **kwargs):
        super().__init__('yellow_lane_filter', **kwargs)
        resolve_inputs(self, {'bev': BEV_IMAGE}, {YELLOW_BEV_IMAGE, CAMERA_COMMAND, DRIVE, PREVIEW})
        self.preserve_dim = self.declare_parameter('preserve_dim', False).value
        self.bridge = CvBridge()
        self.pub = fixed_publisher(self, Image, YELLOW_BEV_IMAGE, 1)
        self.create_subscription(Image, BEV_IMAGE, self.on_image, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

    def on_image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            filtered = self.bridge.cv2_to_imgmsg(keep_yellow(frame, self.preserve_dim), encoding='bgr8')
        except (CvBridgeError, cv2.error) as exc:
            self.get_logger().error(f'Cannot filter BEV image: {exc}')
            return
        filtered.header = msg.header
        self.pub.publish(filtered)


def main(args=None):
    run_node(YellowLaneFilter, args)
