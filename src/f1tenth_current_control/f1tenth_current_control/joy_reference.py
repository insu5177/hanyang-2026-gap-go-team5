"""Provide manual speed references and a hold-to-run enable for the current controller."""
import math
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool


class JoyReference(Node):
    def __init__(self):
        super().__init__('joy_reference')
        self.manual = self.declare_parameter('manual', True).value
        self.max_speed = self.declare_parameter('max_speed', 0.6).value
        if not math.isfinite(self.max_speed) or self.max_speed <= 0:
            raise ValueError('max_speed must be finite and positive')
        self.reference = None
        if self.manual:
            self.reference = self.create_publisher(AckermannDriveStamped, '/control/joystick_drive', 1)
        self.enable = self.create_publisher(Bool, '/control/enable', 1)
        self.last_input = None
        self.released = False
        self.armed = False
        self.create_subscription(Joy, '/joy', self.receive, qos_profile_sensor_data)

    def receive(self, msg):
        now = time.monotonic()
        if self.last_input is None or now - self.last_input > 0.25:
            self.released = self.armed = False
        self.last_input = now
        valid = len(msg.buttons) > 5
        throttle = steer = 0.0
        if self.manual:
            valid = valid and len(msg.axes) > 4
            if valid:
                steer, throttle = msg.axes[0], msg.axes[4]
                valid = all(math.isfinite(v) and abs(v) <= 1.0 for v in (steer, throttle))
        held = valid and (bool(msg.buttons[4]) or bool(msg.buttons[5]))
        if not valid:
            self.released = self.armed = False
        elif not held:
            self.released = True
            self.armed = False
        elif self.released:
            self.armed = abs(throttle) <= 0.1
            self.released = False
        if self.reference is not None:
            ref = AckermannDriveStamped()
            ref.header.stamp = self.get_clock().now().to_msg()
            if self.armed:
                ref.drive.speed = self.max_speed * max(0.0, throttle - 0.1) / 0.9
                ref.drive.steering_angle = 0.12 * steer
            self.reference.publish(ref)
        self.enable.publish(Bool(data=self.armed))


def main(args=None):
    rclpy.init(args=args)
    node = JoyReference()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
