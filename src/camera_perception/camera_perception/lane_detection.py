import time
import cv2
import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, String
from cv_bridge import CvBridge

from .corner_lane import CornerWidthTracker, WIDE_SIZE, detect_corner, detect_wide_corner
from .frame_timing import FrameTiming
from .corner_target import CornerDriveCommand, STEERING_PATH_MODES
from .yellow_recovery import YellowRecovery


class LaneDetection(Node):
    def __init__(self):
        super().__init__('lane_detection')
        self.bridge = CvBridge()
        self.show_debug = self.declare_parameter('show_debug', True).value
        self.frame_timing = (
            FrameTiming(self.get_clock(), self.get_logger(), 'lane')
            if self.declare_parameter('timing_debug', False).value else None
        )

        self.corner_profile = self.declare_parameter(
            "corner_profile", False
        ).value

        self.yellow_recovery = (
            YellowRecovery() if self.declare_parameter(
                'yellow_recovery', False
            ).value else None
        )
        if self.yellow_recovery is not None and self.corner_profile:
            raise ValueError('yellow_recovery requires the generic pixel BEV profile')
        self.corner_geometry = self.declare_parameter('corner_geometry', True).value
        self.strong_first = self.declare_parameter('strong_first', True).value
        self.corner_tracker = CornerWidthTracker() if self.corner_profile else None
        lane_speed = self.declare_parameter('lane_speed', 0.0).value
        lane_steering_limit = self.declare_parameter('lane_steering_limit', 0.0).value
        self.drive_command = CornerDriveCommand(lane_speed, lane_steering_limit)
        if lane_speed > 0 and not self.corner_profile:
            raise ValueError('lane_speed requires corner_profile')
        self.lane_cmd_pub = (
            self.create_publisher(AckermannDriveStamped, '/lane_cmd', 1)
            if lane_speed > 0 else None
        )
        self.last_lane_width_px = None
        self.last_width_fit = None
        self.last_two_lane_time = float('-inf')
        self.fallback_timeout = 6.0

        # 이전 프레임의 차선 위치를 저장
        self.prev_left_fit = None
        self.prev_right_fit = None

        self.sub = self.create_subscription(
            Image, '/camera/bev/image_raw',
            self.callback, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        )

        self.pub = self.create_publisher(
            Image, '/camera/lane/image_raw', 10
        )

        self.waypoint_pub = self.create_publisher(
            Float32MultiArray,
            '/camera/lane/waypoints_px',
            10
        )

        self.status_pub = self.create_publisher(
            String, '/camera/lane/status', 10
        )

        self.get_logger().info(
            'Sliding Window Lane Detection started; tape_backend=python'
        )

    def find_lane(self, mask, base_x, color, result):
        h, w = mask.shape

        nwindows = 10
        window_height = h // nwindows
        margin = max(45, int(w * 0.12))
        minpix = 8

        nonzero_y, nonzero_x = mask.nonzero()

        current_x = int(base_x)
        lane_points = []
        valid_windows = 0

        for window in range(nwindows):
            y_low = h - (window + 1) * window_height
            y_high = h - window * window_height

            x_low = max(0, current_x - margin)
            x_high = min(w, current_x + margin)

            cv2.rectangle(
                result,
                (x_low, y_low),
                (x_high, y_high),
                color, 1
            )

            good = (
                (nonzero_y >= y_low) &
                (nonzero_y < y_high) &
                (nonzero_x >= x_low) &
                (nonzero_x < x_high)
            )

            xs = nonzero_x[good]
            ys = nonzero_y[good]

            if len(xs) >= minpix:
                current_x = int(np.median(xs))
                lane_points.append((
                    float(np.median(ys)),
                    float(np.median(xs))
                ))
                valid_windows += 1

        if valid_windows < 3:
            return None

        points = np.array(lane_points)
        y = points[:, 0]
        x = points[:, 1]

        # x = a*y^2 + b*y + c
        fit = np.polyfit(y, x, 2)

        return fit

    def publish_detection(self, result, valid_centers, lane_mode, header):
        drive_centers = valid_centers if lane_mode in STEERING_PATH_MODES else ()
        waypoints = Float32MultiArray()
        waypoints.data = [float(value) for point in drive_centers for value in point]
        self.waypoint_pub.publish(waypoints)

        status = String()
        status.data = f'{lane_mode} | waypoints={len(drive_centers)}'
        recovery = getattr(self, 'last_recovery', None)
        if self.yellow_recovery is not None and recovery is not None:
            status.data += (f' | evidence={recovery.evidence} | V={recovery.threshold}'
                            f' | speed_scale={recovery.speed_scale:.2f}')
        if lane_mode == 'SHORT_PATH':
            status.data += f' | diagnostic_points={len(valid_centers)}'
        self.status_pub.publish(status)

        if result is None:
            return
        output = self.bridge.cv2_to_imgmsg(result, encoding='bgr8')
        output.header = header
        self.pub.publish(output)

        if self.show_debug:
            cv2.imshow('Lane Detection', result)
            cv2.waitKey(1)

    def callback(self, msg):
        timing = self.frame_timing
        started = timing.start(msg.header.stamp) if timing is not None else None
        failed = False
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )
            if timing is not None:
                timing.mark('convert')

            if self.yellow_recovery is not None:
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                self.last_recovery = recovered = self.yellow_recovery.update(frame, stamp)
                overlay = frame.copy()
                if recovered.centers:
                    cv2.polylines(overlay, [np.int32(recovered.centers)], False, (0, 255, 0), 2)
                cv2.putText(overlay, f'{recovered.mode} {recovered.evidence} V={recovered.threshold}',
                            (12, 30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 255), 2)
                # Unknown rejection modes publish no drive waypoints.
                self.publish_detection(overlay, recovered.centers, recovered.mode, msg.header)
                if timing is not None:
                    timing.mark('recovery_and_publish')
                return

            if self.corner_profile:
                detector = detect_wide_corner if frame.shape[:2] == WIDE_SIZE[::-1] else detect_corner
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                overlay, centers, mode, _ = detector(
                    frame, self.corner_tracker, stamp or time.monotonic(),
                    draw=False, timing=timing, strong_first=self.strong_first,
                    corner_geometry=self.corner_geometry,
                )
                if timing is not None:
                    timing.mark('detect')
                if self.lane_cmd_pub is not None:
                    now = self.get_clock().now()
                    speed, angle = self.drive_command.update(centers, mode, stamp, now.nanoseconds * 1e-9)
                    command = AckermannDriveStamped()
                    command.header.stamp = msg.header.stamp if speed > 0 else now.to_msg()
                    command.drive.speed = speed
                    command.drive.steering_angle = angle
                    self.lane_cmd_pub.publish(command)
                if timing is not None:
                    timing.mark('command')
                self.publish_detection(overlay, centers, mode, msg.header)
                if timing is not None:
                    timing.mark('detection_publish')
                return

            h, w = frame.shape[:2]
            result = frame.copy()

            hsv = cv2.cvtColor(
                frame, cv2.COLOR_BGR2HSV
            )

            white = cv2.inRange(
                hsv, (0, 0, 180),
                (179, 70, 255)
            )
            lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
            l_med = float(np.median(lab[h // 2:, :, 0]))
            b_ch = lab[:, :, 2]
            b_med = float(np.median(b_ch[h // 2:, :]))
            b_off = 7.0 if l_med < 100.0 else 12.0
            b_floor = 133 if l_med < 100.0 else 140
            b_thr = max(b_floor, int(b_med + b_off))
            s_min = 25 if l_med < 100.0 else 35
            v_min = 15 if l_med < 100.0 else 20
            yellow_hsv = cv2.inRange(hsv, (14, s_min, v_min), (46, 255, 255))
            yellow_bright = cv2.bitwise_and(yellow_hsv, (b_ch >= b_thr).astype(np.uint8) * 255)
            l_ch = lab[:, :, 0]
            dark_hsv = cv2.inRange(hsv, (14, 20, 12), (46, 255, 255))
            dark_b_thr = max(130, int(b_med + 5.0))
            yellow_dark = cv2.bitwise_and(dark_hsv, ((l_ch < 110) & (b_ch >= dark_b_thr)).astype(np.uint8) * 255)
            yellow = cv2.bitwise_or(yellow_bright, yellow_dark)

            # 실제 트랙의 청록색 테이프 검출
            cyan = cv2.inRange(
                hsv,
                (82, 40, 45),
                (102, 255, 255)
            )

            # Course uses yellow tape only; skip white/cyan to avoid floor glare without needing an extra filter node
            mask = yellow

            kernel = np.ones((3, 3), np.uint8)
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_OPEN, kernel
            )

            # 아래쪽 절반에서 차선 시작점 탐색
            histogram = np.sum(
                mask[h // 2:, :] > 0,
                axis=0
            )

            midpoint = w // 2

            left_base = int(
                np.argmax(histogram[:midpoint])
            )

            right_base = int(
                np.argmax(histogram[midpoint:]) +
                midpoint
            )

            left_fit = None
            right_fit = None

            if histogram[left_base] > 5:
                left_fit = self.find_lane(
                    mask, left_base,
                    (255, 0, 0), result
                )

            if histogram[right_base] > 5:
                right_fit = self.find_lane(
                    mask, right_base,
                    (0, 0, 255), result
                )

            # 이전 차선 위치와 현재 후보의 연속성 검사
            now = time.monotonic()
            reference_y = h * 0.6
            max_lane_jump = w * 0.28

            if (
                now - self.last_two_lane_time <= 0.5
            ):
                if left_fit is not None and self.prev_left_fit is not None:
                    jump = abs(
                        np.polyval(left_fit, reference_y)
                        - np.polyval(self.prev_left_fit, reference_y)
                    )
                    if jump > max_lane_jump:
                        left_fit = None

                if right_fit is not None and self.prev_right_fit is not None:
                    jump = abs(
                        np.polyval(right_fit, reference_y)
                        - np.polyval(self.prev_right_fit, reference_y)
                    )
                    if jump > max_lane_jump:
                        right_fit = None

            valid_centers = []
            lane_mode = 'NO_LANE'

            sample_ys = range(
                h - 25, int(h * 0.25), -15
            )

            # 양쪽 차선이 검출된 경우
            if left_fit is not None and right_fit is not None:
                widths = []

                for y in sample_ys:
                    lx = int(np.polyval(left_fit, y))
                    rx = int(np.polyval(right_fit, y))
                    width = rx - lx

                    if not (0.2 * w < width < 0.8 * w):
                        continue
                    if not (0 <= lx < w and 0 <= rx < w):
                        continue

                    widths.append(width)
                    center = (lx + rx) // 2
                    valid_centers.append((center, y))

                    cv2.circle(result, (lx, y), 4, (255, 0, 0), -1)
                    cv2.circle(result, (rx, y), 4, (0, 0, 255), -1)
                    cv2.circle(result, (center, y), 5, (0, 255, 0), -1)

                # 양쪽 차선의 폭이 일정한지 검증
                width_consistent = False

                if len(widths) >= 6:
                    median_width = float(np.median(widths))
                    width_variation = (
                        max(widths) - min(widths)
                    ) / median_width

                    width_consistent = width_variation <= 0.55

                if len(valid_centers) >= 6 and width_consistent:
                    self.last_lane_width_px = median_width
                    self.last_width_fit = right_fit - left_fit
                    self.last_two_lane_time = now

                    # 정상 검출된 좌우 차선 위치 기억
                    self.prev_left_fit = left_fit.copy()
                    self.prev_right_fit = right_fit.copy()
                    lane_mode = 'BOTH_LANES'
                else:
                    valid_centers = []

            # 최근 양쪽 차선 검출 이력이 있고
            # 한쪽만 검출되었거나 코너에서 폭 검증이 깨진 경우 바깥쪽/유효 차선으로 임시 추정
            if (
                lane_mode == 'NO_LANE'
                and (left_fit is not None or right_fit is not None)
            ):
                width = self.last_lane_width_px if self.last_lane_width_px is not None else float(w) * 0.45
                if left_fit is not None and right_fit is not None:
                    if self.prev_left_fit is not None and self.prev_right_fit is not None:
                        plx = float(np.polyval(self.prev_left_fit, reference_y))
                        prx = float(np.polyval(self.prev_right_fit, reference_y))
                        lx_now = float(np.polyval(left_fit, reference_y))
                        rx_now = float(np.polyval(right_fit, reference_y))
                        candidates = [
                            (abs(lx_now - plx), left_fit, True),
                            (abs(lx_now - prx), left_fit, False),
                            (abs(rx_now - plx), right_fit, True),
                            (abs(rx_now - prx), right_fit, False),
                        ]
                        _, chosen_fit, use_left = min(candidates, key=lambda item: item[0])
                    else:
                        use_left = abs(left_fit[0]) <= abs(right_fit[0])
                        chosen_fit = left_fit if use_left else right_fit
                elif left_fit is not None:
                    chosen_fit = left_fit
                    use_left = True
                    # Prevent right outer tape crossing midpoint from flipping into a left lane
                    if self.prev_left_fit is not None and self.prev_right_fit is not None:
                        x_now = float(np.polyval(chosen_fit, reference_y))
                        d_left = abs(x_now - float(np.polyval(self.prev_left_fit, reference_y)))
                        d_right = abs(x_now - float(np.polyval(self.prev_right_fit, reference_y)))
                        if d_right < d_left:
                            use_left = False
                else:
                    chosen_fit = right_fit
                    use_left = False
                    # Symmetric guard: left outer tape crossing midpoint in right turns
                    if self.prev_left_fit is not None and self.prev_right_fit is not None:
                        x_now = float(np.polyval(chosen_fit, reference_y))
                        d_left = abs(x_now - float(np.polyval(self.prev_left_fit, reference_y)))
                        d_right = abs(x_now - float(np.polyval(self.prev_right_fit, reference_y)))
                        if d_left < d_right:
                            use_left = True

                # Geometric slope override: in sharp corners the single visible tape is the outer arc
                x_top = float(np.polyval(chosen_fit, int(h * 0.25)))
                x_bot = float(np.polyval(chosen_fit, h - 25))
                if x_top - x_bot < -50.0:
                    use_left = False
                elif x_top - x_bot > 50.0:
                    use_left = True

                for y in sample_ys:
                    local_width = (
                        float(np.polyval(self.last_width_fit, y))
                        if self.last_width_fit is not None
                        else width
                    )
                    local_width = float(np.clip(local_width, 0.25 * w, 0.75 * w))

                    # Shift single-lane corner target slightly toward outer arc (0.40 vs 0.50) to compensate Ackermann inner-wheel off-tracking
                    if use_left:
                        lx = float(np.polyval(chosen_fit, y))
                        center = int(lx + 0.38 * local_width)
                    else:
                        rx = float(np.polyval(chosen_fit, y))
                        center = int(rx - 0.38 * local_width)
                    # Allow one estimated edge outside image in sharp corners; require center inside
                    if not (0 <= center < w):
                        continue
                    valid_centers.append((center, y))

                    cv2.circle(
                        result, (center, y), 5, (0, 165, 255), -1
                    )

                if len(valid_centers) >= 5:
                    lane_mode = 'ESTIMATED'
                    if use_left:
                        self.prev_left_fit = chosen_fit.copy()
                        if self.last_width_fit is not None:
                            self.prev_right_fit = chosen_fit + self.last_width_fit
                    else:
                        self.prev_right_fit = chosen_fit.copy()
                        if self.last_width_fit is not None:
                            self.prev_left_fit = chosen_fit - self.last_width_fit
                else:
                    valid_centers = []

            # 차선이 없거나 신뢰하기 어려운 경우
            if lane_mode == 'NO_LANE':
                valid_centers = []

            # 중심점 연결
            if len(valid_centers) >= 2:
                pts = np.array(
                    valid_centers, dtype=np.int32
                )
                cv2.polylines(
                    result, [pts],
                    False, (0, 255, 0), 2
                )

            cv2.putText(
                result, lane_mode,
                (15, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0) if len(valid_centers) >= 5
                else (0, 0, 255),
                2
            )

            self.publish_detection(result, valid_centers, lane_mode, msg.header)
            if timing is not None:
                timing.mark('generic_detect_and_publish')

        except Exception as e:
            failed = True
            self.get_logger().error(str(e))
        finally:
            if timing is not None:
                timing.finish(started, failed)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetection()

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
