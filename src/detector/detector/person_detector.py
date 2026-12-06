import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from ultralytics import YOLO


class PersonDetector(Node):
    def __init__(self):
        super().__init__('person_detector')

        self.declare_parameter('image_topic', '/rgbd_camera/image')
        self.declare_parameter('detections_topic', '/person_detections')
        self.declare_parameter('model', 'yolov8n.pt')
        self.declare_parameter('confidence', 0.5)
        self.declare_parameter('max_rate', 2.0)
        self.declare_parameter('image_size', 640)
        self.declare_parameter('show_image', False)

        image_topic = self.get_parameter('image_topic').value
        detections_topic = self.get_parameter('detections_topic').value
        model_name = self.get_parameter('model').value

        self.confidence = float(self.get_parameter('confidence').value)
        self.max_rate = float(self.get_parameter('max_rate').value)
        self.image_size = int(self.get_parameter('image_size').value)
        self.show_image = bool(self.get_parameter('show_image').value)

        self.bridge = CvBridge()
        self.model = YOLO(model_name)
        self.last_frame = 0.0
        self.frames = 0

        self.publisher = self.create_publisher(
            Detection2DArray, detections_topic, 10
        )
        self.image_publisher = self.create_publisher(
            Image, '/person_detector/image', 10
        ) if self.show_image else None

        self.subscription = self.create_subscription(
            Image, image_topic, self.on_image, qos_profile_sensor_data
        )
        self.get_logger().info(
            f'Person detector ready: {image_topic} -> {detections_topic}'
        )

    def on_image(self, msg):
        now = time.monotonic()
        if self.max_rate > 0 and now - self.last_frame < 1.0 / self.max_rate:
            return
        self.last_frame = now

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            prediction = self.model.predict(
                frame,
                conf=self.confidence,
                imgsz=self.image_size,
                classes=[0],
                verbose=False
            )[0]
        except Exception as error:
            self.get_logger().error(f'Could not process image: {error}')
            return

        detections = Detection2DArray()
        detections.header = msg.header

        for box in prediction.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            score = float(box.conf[0])

            detection = Detection2D()
            detection.header = msg.header
            detection.bbox.center.position.x = (x1 + x2) / 2.0
            detection.bbox.center.position.y = (y1 + y2) / 2.0
            detection.bbox.size_x = x2 - x1
            detection.bbox.size_y = y2 - y1

            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id = 'person'
            result.hypothesis.score = score
            detection.results.append(result)
            detections.detections.append(detection)

            if self.show_image:
                cv2.rectangle(
                    frame, (int(x1), int(y1)), (int(x2), int(y2)),
                    (0, 255, 0), 2
                )
                cv2.putText(
                    frame, f'person {score:.2f}', (int(x1), max(15, int(y1) - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1
                )

        self.publisher.publish(detections)
        self.frames += 1

        if self.show_image:
            image = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            image.header = msg.header
            self.image_publisher.publish(image)

        if self.frames % 10 == 0 or detections.detections:
            self.get_logger().info(
                f'Frame {self.frames}: {len(detections.detections)} people'
            )


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = PersonDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
