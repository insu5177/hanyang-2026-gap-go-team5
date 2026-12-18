import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge

from .corner_lane import warp_wide_corner
from .frame_timing import FrameTiming
from .bev_maps import corner_rectification_maps


class BEVNode(Node):
    def __init__(self):
        super().__init__('bev_node')

        self.bridge = CvBridge()
        self.show_debug = self.declare_parameter('show_debug', True).value
        self.frame_timing = (
            FrameTiming(self.get_clock(), self.get_logger(), 'bev')
            if self.declare_parameter('timing_debug', False).value else None
        )
        self.corner_profile = self.declare_parameter(
            "corner_profile", False
        ).value
        # Single-pass resampling changes threshold evidence; keep it opt-in.
        self.fuse_rectification = self.declare_parameter('fuse_rectification', False).value
        self.cached_H = None
        self.cached_size = None
        self.waiting_info_warned = False
        self.camera_info = None
        self.rectification_key = None
        self.rectification_maps = None
        self.fused_maps = None
        info_topic = self.declare_parameter('camera_info_topic', '').value
        if info_topic:
            self.create_subscription(CameraInfo, info_topic, self.receive_camera_info, qos_profile_sensor_data)
        self.rectify_raw = bool(info_topic)

        # 입력 이미지 토픽을 파라미터로 설정
        self.declare_parameter(
            'image_topic', '/camera/image_rect'
        )

        topic = self.get_parameter(
            'image_topic'
        ).value

        self.subscription = self.create_subscription(
            Image,
            topic,
            self.image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        )

        self.publisher = self.create_publisher(
            Image,
            '/camera/bev/image_raw',
            1
        )

        self.get_logger().info(
            f'BEV node started. Input: {topic}'
        )

    def image_callback(self, msg):
        timing = self.frame_timing
        started = timing.start(msg.header.stamp) if timing is not None else None
        failed = False
        try:
            if self.rectify_raw and not self.rectification_ready(msg):
                if not self.waiting_info_warned:
                    self.get_logger().warn('Waiting for matching, valid CameraInfo for BEV rectification')
                    self.waiting_info_warned = True
                return
            self.waiting_info_warned = False
            # CvBridge uses the message Bayer encoding to demosaic directly to
            # BGR, avoiding an intermediate full-resolution ROS color message.
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )

            if timing is not None:
                timing.mark('bev_convert')

            # 원본 1920x1200 -> BEV 처리 960x600
            fused = self.rectify_raw and self.fuse_rectification and self.fused_maps is not None
            if fused:
                bev = cv2.remap(frame, *self.fused_maps, cv2.INTER_LINEAR)
            elif self.rectify_raw:
                frame = cv2.remap(frame, *self.rectification_maps, cv2.INTER_LINEAR)
            else:
                frame = cv2.resize(frame, (960, 600), interpolation=cv2.INTER_AREA)

            if timing is not None:
                timing.mark('bev_fused' if fused else 'bev_rectify_resize')

            if fused:
                pass
            elif self.corner_profile:
                bev = warp_wide_corner(frame)
            else:
                h, w = frame.shape[:2]

                # 실제 트랙의 960x600 영상에서 선택한 BEV 예비 보정 좌표
                src = np.float32([
                    [290, 365],
                    [615, 365],
                    [700, 420],
                    [220, 420],
                ])

                dst = np.float32([
                    [0.25 * w, 0],
                    [0.75 * w, 0],
                    [0.75 * w, h],
                    [0.25 * w, h]
                ])

                # 해상도가 같으면 Homography 재사용
                if self.cached_size != (w, h):
                    self.cached_H = cv2.getPerspectiveTransform(
                        src, dst
                    )
                    self.cached_size = (w, h)

                bev = cv2.warpPerspective(
                    frame, self.cached_H, (w, h)
                )

            if timing is not None:
                timing.mark('bev_warp')

            bev_msg = self.bridge.cv2_to_imgmsg(
                bev, encoding='bgr8'
            )
            bev_msg.header = msg.header

            self.publisher.publish(bev_msg)

            if self.show_debug:
                cv2.imshow('Original Camera', frame)
                cv2.imshow('BEV View', bev)
                cv2.waitKey(1)

        except Exception as e:
            failed = True
            self.get_logger().error(str(e))
        finally:
            if timing is not None:
                timing.finish(started, failed)

    def receive_camera_info(self, msg):
        self.camera_info = msg

    def rectification_ready(self, msg):
        info = self.camera_info
        if (info is None or info.header.frame_id != msg.header.frame_id
                or (info.width, info.height) != (msg.width, msg.height)
                or info.distortion_model not in ('plumb_bob', 'rational_polynomial')):
            return False
        key = (info.width, info.height, tuple(info.k), tuple(info.d), tuple(info.r), tuple(info.p))
        if key != self.rectification_key:
            intrinsic = np.array(info.k).reshape(3, 3)
            projection = np.array(info.p).reshape(3, 4)[:, :3].copy()
            if (not all(np.isfinite(values).all() for values in key[2:])
                    or min(intrinsic[0, 0], intrinsic[1, 1], projection[0, 0], projection[1, 1]) <= 0):
                return False
            projection[0] *= 960 / msg.width
            projection[1] *= 600 / msg.height
            self.rectification_maps = cv2.initUndistortRectifyMap(
                intrinsic, np.array(info.d), np.array(info.r).reshape(3, 3),
                projection, (960, 600), cv2.CV_16SC2,
            )
            if self.fuse_rectification:
                if self.corner_profile:
                    self.fused_maps = corner_rectification_maps(
                        intrinsic, np.array(info.d), np.array(info.r).reshape(3, 3), projection,
                    )
                else:
                    src_pts = np.float32([[290, 365], [615, 365], [700, 420], [220, 420]])
                    dst_pts = np.float32([[240, 0], [720, 0], [720, 600], [240, 600]])
                    H = cv2.getPerspectiveTransform(src_pts, dst_pts)
                    self.fused_maps = cv2.initUndistortRectifyMap(
                        intrinsic, np.array(info.d), np.array(info.r).reshape(3, 3),
                        H @ projection, (960, 600), cv2.CV_16SC2,
                    )
            self.rectification_key = key
        return True


def main(args=None):
    cv2.setNumThreads(1)
    rclpy.init(args=args)
    node = BEVNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if node.show_debug:
            cv2.destroyAllWindows()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
