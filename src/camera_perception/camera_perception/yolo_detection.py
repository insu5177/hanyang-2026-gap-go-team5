import json
import time
from pathlib import Path

import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from ultralytics import YOLO


class YOLODetection(Node):
    def __init__(self):
        super().__init__('yolo_detection')

        self.bridge = CvBridge()
        self.show_debug = self.declare_parameter('show_debug', True).value

        default_model = (
            Path(get_package_share_directory('camera_perception'))
            / 'config' / 'yolo11n.pt'
        )
        model_path = self.declare_parameter('model_path', str(default_model)).value
        self.model = YOLO(str(model_path))

        # 원본 카메라 영상 구독
        self.sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        # Bounding Box가 표시된 영상
        self.image_pub = self.create_publisher(
            Image,
            '/camera/detection/image_raw',
            10
        )

        # 객체 정보 JSON 메시지
        self.detection_pub = self.create_publisher(
            String,
            '/camera/detections',
            10
        )

        self.last_process = 0.0

        self.get_logger().info(
            'YOLO Detection + Object Publisher started'
        )

    def image_callback(self, msg):
        now = time.monotonic()

        # 최대 약 5Hz로 처리
        if now - self.last_process < 0.2:
            return

        self.last_process = now

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )

            # YOLO 처리용 영상만 축소
            small_frame = cv2.resize(
                frame, (960, 600),
                interpolation=cv2.INTER_AREA
            )

            scale_x = frame.shape[1] / small_frame.shape[1]
            scale_y = frame.shape[0] / small_frame.shape[0]

            start = time.perf_counter()

            results = self.model.predict(
                small_frame,
                conf=0.35,
                imgsz=416,
                device='cpu',
                verbose=False
            )

            processing_ms = (
                time.perf_counter() - start
            ) * 1000

            result = results[0]
            detections = []

            # 검출된 객체마다 정보 추출
            for box in result.boxes:
                class_id = int(box.cls[0].item())
                confidence = float(box.conf[0].item())

                x1, y1, x2, y2 = (
                    box.xyxy[0].cpu().tolist()
                )

                # Bounding Box를 원본 1920x1200 좌표로 환산
                center_x = (x1 + x2) / 2 * scale_x
                center_y = (y1 + y2) / 2 * scale_y
                width = (x2 - x1) * scale_x
                height = (y2 - y1) * scale_y

                detections.append({
                    'class_id': class_id,
                    'class': result.names[class_id],
                    'confidence': round(confidence, 3),
                    'bbox': [
                        round(center_x, 1),
                        round(center_y, 1),
                        round(width, 1),
                        round(height, 1)
                    ]
                })

            # ROS2 객체 데이터 발행
            data = {
                'frame_id': msg.header.frame_id,
                'stamp_sec': msg.header.stamp.sec,
                'stamp_nanosec': msg.header.stamp.nanosec,
                'image_width': frame.shape[1],
                'image_height': frame.shape[0],
                'detections': detections
            }

            detection_msg = String()
            detection_msg.data = json.dumps(data)

            self.detection_pub.publish(detection_msg)

            # 검출 영상 발행
            annotated = cv2.resize(
                result.plot(), (frame.shape[1], frame.shape[0]),
                interpolation=cv2.INTER_LINEAR
            )

            cv2.putText(
                annotated,
                f'Objects: {len(detections)} | '
                f'{processing_ms:.1f} ms',
                (15, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2
            )

            image_msg = self.bridge.cv2_to_imgmsg(
                annotated, encoding='bgr8'
            )
            image_msg.header = msg.header

            self.image_pub.publish(image_msg)

            if self.show_debug:
                cv2.imshow('YOLO ROS2 Detection', annotated)
                cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(str(e))


def main(args=None):
    rclpy.init(args=args)
    node = YOLODetection()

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
