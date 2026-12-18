"""Wrap the team detector to use outputs from one BEV image callback."""

from dataclasses import replace
import math
import cv2

from camera_perception.lane_detection import LaneDetection
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .camera_core import CameraFrame
from .core import LaneState, clamp, parse_lane_state, stamp_is_fresh
from .ros_runtime import run_node
from .ros_topics import BEV_IMAGE, CAMERA_FRAME, fixed_publisher


def lane_frame(stamp, frame_id, lane, waypoints, width, target_y, kp):
    data = getattr(waypoints, 'data', ())
    if waypoints is not None and lane == LaneState.LOST and not data:
        return CameraFrame(stamp, frame_id, lane, 'INVALID_PATH')
    if (lane in (LaneState.BOTH, LaneState.ESTIMATED) and width > 0
            and len(data) >= 2 and not len(data) % 2 and all(map(math.isfinite, data))):
        pts = list(zip(data[::2], data[1::2]))
        target_x, _ = min(pts, key=lambda point: abs(point[1] - target_y))
        center = width / 2.
        heading_term = 0.0
        near_pts = [p for p in pts if p[1] >= 280.0]
        if len(near_pts) >= 4:
            top_n = min(near_pts, key=lambda p: p[1])
            bot_n = max(near_pts, key=lambda p: p[1])
            if bot_n[1] - top_n[1] >= 60.0:
                heading_term = 0.25 * (top_n[0] - bot_n[0]) / center
        eff_kp = kp * 1.15 if lane == LaneState.ESTIMATED else kp
        raw_norm = eff_kp * (target_x - center) / center + heading_term
        normalized = clamp(raw_norm, -1., 1.)
        return CameraFrame(stamp, frame_id, lane, 'VALID_PATH', normalized)
    # A failed detector callback cannot certify a healthy NO_LANE observation.
    return CameraFrame(stamp, frame_id, LaneState.LOST, 'INVALID_PATH', 0.)


class FrameCapture:
    def __init__(self, publisher):
        self.publisher = publisher
        self.message = None

    def publish(self, message):
        self.message = message
        self.publisher.publish(message)


class StampedLaneDetector(LaneDetection):
    def __init__(self):
        super().__init__()
        expected_topic = self.declare_parameter('expected_bev_topic', BEV_IMAGE).value
        if self.sub.topic_name != expected_topic:
            raise ValueError('Resolved BEV topic differs from the selected camera pipeline')
        self.waypoint_pub = FrameCapture(self.waypoint_pub)
        self.status_pub = FrameCapture(self.status_pub)
        self.frame_pub = fixed_publisher(self, String, CAMERA_FRAME, 10)
        self.last_stamp = 0
        self.smooth_norm = None
        self.frame_timeout = self.declare_parameter('frame_timeout', .30).value
        if not math.isfinite(self.frame_timeout) or self.frame_timeout <= 0:
            raise ValueError('Invalid camera frame timeout')
        self.target_y = self.declare_parameter('target_y', 350.).value
        self.kp = self.declare_parameter('kp', 1.).value
        if not all(map(math.isfinite, (self.target_y, self.kp))) or self.kp <= 0:
            raise ValueError('Invalid lane steering parameters')
        self._odom_speed = 0.0
        self._last_cam_scale = 0.58
        self._corner_brake_min_until = 0.0
        self._corner_brake_max_until = 0.0
        self.create_subscription(
            Odometry, '/vesc/odom', self._odom_cb,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def _odom_cb(self, msg):
        v = msg.twist.twist.linear.x
        if math.isfinite(v):
            self._odom_speed = abs(v)

    def callback(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if (self.count_publishers(self.sub.topic_name) > 1
                or not msg.header.frame_id.strip() or stamp <= self.last_stamp
                or not stamp_is_fresh(stamp, self.get_clock().now().nanoseconds, self.frame_timeout)):
            return
        self.last_stamp = stamp
        self.waypoint_pub.message = self.status_pub.message = None
        super().callback(msg)
        status = self.status_pub.message
        lane = parse_lane_state(status.data) if status is not None else None
        frame = lane_frame(
            stamp, msg.header.frame_id, lane, self.waypoint_pub.message, (960 if self.corner_profile else msg.width), self.target_y, self.kp,
        )
        recovery = getattr(self, 'last_recovery', None)
        scale = 1.0
        if getattr(self, 'yellow_recovery', None) is not None and recovery is not None and recovery.centers:
            scale = min(scale, recovery.speed_scale)
        # Single-stage smoothing is handled in section_switch core.py to avoid double EMA phase lag
        self.smooth_norm = frame.normalized if (frame.path == 'VALID_PATH' and frame.normalized is not None) else None
        # corner_slowdown: cap camera straight at 0.65x (~1.30 m/s) and corners at 0.30x (~0.60 m/s) while LiDAR stays 2.0 m/s
        if frame.path == 'VALID_PATH' and frame.normalized is not None:
            far_bend = 0.0
            bend_diff = 0.0
            wp_data = getattr(self.waypoint_pub.message, 'data', ())
            wp_w = 960 if self.corner_profile else msg.width
            if wp_w > 0 and len(wp_data) >= 4 and not len(wp_data) % 2:
                wp_pts = sorted(zip(wp_data[::2], wp_data[1::2]), key=lambda p: p[1])
                top_k = wp_pts[:min(4, len(wp_pts))]
                bot_k = wp_pts[-min(3, len(wp_pts)):]
                far_x = sum(p[0] for p in top_k) / len(top_k)
                near_x = sum(p[0] for p in bot_k) / len(bot_k)
                far_bend = abs(far_x - wp_w / 2.) / (wp_w / 2.)
                bend_diff = abs(far_x - near_x) / (wp_w / 2.)
            turn = max(abs(frame.normalized), 0.90 * far_bend)
            now_s = stamp * 1e-9
            # Trigger initial corner brake earlier (bend_diff > 0.14) and hold until >=0.55s AND speed<=1.55 m/s (max 0.85s)
            if (bend_diff > 0.11 or far_bend > 0.24) and abs(frame.normalized) < 0.55 and now_s > self._corner_brake_max_until + 0.7:
                self._corner_brake_min_until = now_s + 0.25
                self._corner_brake_max_until = now_s + 0.45
            braking = (turn > 0.14) and (
                (now_s < self._corner_brake_min_until) or (
                    now_s < self._corner_brake_max_until and self._odom_speed > 1.40
                )
            )
            if braking:
                cam_scale = 0.355
            elif turn <= 0.12:
                cam_scale = 0.62
            else:
                u = min(1.0, (turn - 0.12) / 0.45)
                cam_scale = max(0.385, 0.62 - 0.235 * (u ** 0.85))
            if frame.lane == LaneState.ESTIMATED:
                cam_scale = min(cam_scale, 0.395)
            if abs(frame.normalized) > 0.18:
                cam_scale = min(cam_scale, 0.68)
            # Faster exit acceleration ramp so straightaway accelerates immediately after corner exit
            if cam_scale > self._last_cam_scale:
                cam_scale = min(cam_scale, self._last_cam_scale + 0.18)
            self._last_cam_scale = cam_scale
            scale = min(scale, cam_scale)
            # Speed-dependent steering gain scheduling: compensate yaw_rate ~ v * tan(delta) at high speed
            if self._odom_speed > 1.2:
                steer_scale = max(0.72, 1.0 / (1.0 + 0.25 * (self._odom_speed - 1.2)))
                frame = replace(frame, normalized=clamp(frame.normalized * steer_scale, -1.0, 1.0))
        if scale < 1.0:
            frame = replace(frame, speed_scale=scale)
        self.frame_pub.publish(String(data=frame.encode()))


def main(args=None):
    cv2.setNumThreads(1)
    run_node(StampedLaneDetector, args)
