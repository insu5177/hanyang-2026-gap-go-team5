"""Publish a single observation containing the camera command and its reason."""

from dataclasses import asdict, replace
import time

from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String

from .camera_core import CameraAdapter, CameraConfig, CameraFrame, CameraResult
from .core import CameraReason
from .ros_runtime import run_node
from .ros_topics import (
    CAMERA_COMMAND, CAMERA_FRAME, CAMERA_OBSERVATION, DRIVE, ESTOP, HARDWARE_TOPICS, PREVIEW,
    fixed_publisher, resolve_inputs,
)


class CameraCommandNode(Node):
    def __init__(self, **kwargs):
        super().__init__('camera_cmd_adapter', **kwargs)
        config = CameraConfig(**{
            name: self.declare_parameter(name, value).value
            for name, value in asdict(CameraConfig()).items()
        })
        self.input_mode = self.declare_parameter('input_mode', 'stamped').value
        if self.input_mode not in ('stamped', 'legacy'):
            raise ValueError('input_mode must be stamped or legacy')
        track_speed = self.declare_parameter('camera_track_speed', 1.0).value
        if self.declare_parameter('camera_track', False).value:
            if not .5 <= track_speed <= 5.0:
                raise ValueError('camera_track_speed must be between 0.5 and 2.0 m/s')
            config = replace(config, speed=track_speed)
        self.adapter = CameraAdapter(config)
        self.last_result = None
        self.last_published_ns = 0
        self.pub = fixed_publisher(self, AckermannDriveStamped, CAMERA_COMMAND, 1)
        self.observation = fixed_publisher(self, String, CAMERA_OBSERVATION, 10)
        if self.input_mode == 'stamped':
            resolve_inputs(self, {'frame': CAMERA_FRAME}, {
                CAMERA_COMMAND, CAMERA_OBSERVATION, ESTOP, DRIVE, PREVIEW,
            } | HARDWARE_TOPICS)
            self.frame_topic = self.create_subscription(String, CAMERA_FRAME, self.on_frame, 10).topic_name
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_frame(self, msg):
        try:
            frame = CameraFrame.decode(msg.data)
            self.adapter.update(frame, time.monotonic(), self.get_clock().now().nanoseconds)
        except (ValueError, TypeError, OverflowError):
            self.adapter.invalidate()
        self.tick()

    def publish(self, result):
        clock = self.get_clock().now()
        if clock.nanoseconds <= self.last_published_ns:
            return False
        self.last_published_ns = clock.nanoseconds
        self.observation.publish(String(data=result.encode(clock.nanoseconds)))
        # Kept for inspection and compatibility. The selector consumes the atomic observation.
        msg = AckermannDriveStamped()
        msg.header.stamp = clock.to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.speed = float(result.command.speed)
        msg.drive.steering_angle = float(result.command.steer)
        self.pub.publish(msg)
        return True

    def tick(self):
        if self.input_mode == 'legacy':
            result = CameraResult(CameraReason.LEGACY)
        else:
            if self.count_publishers(self.frame_topic) > 1:
                self.adapter.invalidate()
            result = self.adapter.command(time.monotonic(), self.get_clock().now().nanoseconds)
        if result != self.last_result and self.publish(result):
            if self.last_result is None or result.reason != self.last_result.reason:
                self.get_logger().info(result.reason.value)
            self.last_result = result


def main(args=None):
    run_node(CameraCommandNode, args, lambda node: node.publish(CameraResult(CameraReason.STALE)))
