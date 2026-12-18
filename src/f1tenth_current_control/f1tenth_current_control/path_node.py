"""Optional adaptive Pure Pursuit frontend using standard ROS messages."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry, Path
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

from .control import follow_path


def yaw_of(q):
    norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError('Invalid quaternion')
    x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


class PathNode(Node):
    def __init__(self):
        super().__init__('path_tracker')
        defaults = dict(path_topic='/control/path', odom_topic='/car_state/odom',
                        output_topic='/pure_pursuit_cmd', rate=30.0, timeout=0.30,
                        wheelbase=0.33, lookahead_min=0.5, lookahead_max=1.2,
                        lookahead_time=0.4, lateral_accel_max=1.0, decel_max=0.8,
                        speed_max=1.0, goal_tolerance=0.12, max_path_distance=0.75,
                        steering_max=0.35)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.p = {k: self.get_parameter(k).value for k in defaults}
        for key, value in self.p.items():
            if isinstance(value, float) and (not math.isfinite(value) or value <= 0):
                raise ValueError(f'{key} must be positive and finite')
        if self.p['lookahead_min'] > self.p['lookahead_max']:
            raise ValueError('Invalid lookahead range')
        self.path = None
        self.odom = None
        self.tf = Buffer(cache_time=Duration(seconds=5))
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Path, self.p['path_topic'], self.path_cb, qos)
        self.create_subscription(Odometry, self.p['odom_topic'], self.odom_cb, qos)
        self.pub = self.create_publisher(AckermannDriveStamped, self.p['output_topic'], 1)
        self.status = self.create_publisher(String, '/control/path_status', 1)
        self.create_timer(1/self.p['rate'], self.tick)

    def path_cb(self, msg):
        self.path = (time.monotonic(), msg)

    def odom_cb(self, msg):
        self.odom = (time.monotonic(), msg)

    def fresh(self, sample):
        if sample is None or time.monotonic()-sample[0] > self.p['timeout']:
            return False
        stamp = sample[1].header.stamp
        sent = stamp.sec+stamp.nanosec*1e-9
        age = self.get_clock().now().nanoseconds*1e-9-sent
        return sent > 0 and -0.05 <= age <= self.p['timeout']

    def tick(self):
        # Invalid paths produce NO renewed command; downstream timeout latches
        # a fault. Never refresh a frozen invalid reference as a valid zero.
        try:
            if not self.fresh(self.path) or not self.fresh(self.odom):
                raise ValueError('path_or_odom_timeout')
            path = self.path[1]
            odom = self.odom[1]
            if not path.header.frame_id or not odom.header.frame_id:
                raise ValueError('Empty frame')
            if any(p.header.frame_id not in ('', path.header.frame_id) for p in path.poses):
                raise ValueError('Mixed path frames')
            pose = odom.pose.pose
            x, y, yaw = pose.position.x, pose.position.y, yaw_of(pose.orientation)
            speed = odom.twist.twist.linear.x
            if not all(math.isfinite(v) for v in (x, y, yaw, speed)):
                raise ValueError('Non-finite odom')
            if odom.header.frame_id != path.header.frame_id:
                transform = self.tf.lookup_transform(path.header.frame_id, odom.header.frame_id,
                                                      rclpy.time.Time.from_msg(odom.header.stamp))
                t = transform.transform
                rotation = yaw_of(t.rotation)
                x, y = (math.cos(rotation)*x-math.sin(rotation)*y+t.translation.x,
                        math.sin(rotation)*x+math.cos(rotation)*y+t.translation.y)
                yaw += rotation
            points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
            kwargs = {key: self.p[key] for key in ('wheelbase', 'lookahead_min', 'lookahead_max',
                      'lookahead_time', 'lateral_accel_max', 'decel_max', 'speed_max',
                      'goal_tolerance', 'max_path_distance')}
            target_speed, steer = follow_path(points, x, y, yaw, speed, **kwargs)
            if abs(steer) > self.p['steering_max']:
                raise ValueError('Path requires infeasible steering')
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = odom.child_frame_id
            msg.drive.speed = float(target_speed)
            msg.drive.steering_angle = float(steer)
            self.pub.publish(msg)
            self.status.publish(String(data='tracking'))
        except (ValueError, TransformException) as exc:
            self.status.publish(String(data=str(exc)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PathNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
