#!/usr/bin/env python3
"""Run YOLOv8 on a camera image topic and publish one YoloDetection per box."""

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO

from scout_object_detector.msg import YoloDetection


class ObjectDetectionNode(Node):
    """Publish YOLOv8 detections for the configured classes on each camera frame."""

    def __init__(self):
        """Load the model and subscribe to the camera image topic."""
        super().__init__('object_detection_node')

        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('target_classes', ['person'])

        image_topic = self.get_parameter('image_topic').value
        model_path = self.get_parameter('model_path').value
        self._confidence = float(self.get_parameter('confidence_threshold').value)
        target_names = list(self.get_parameter('target_classes').value)

        self._model = YOLO(model_path)
        self._class_ids = [cid for cid, name in self._model.names.items() if name in target_names]
        if not self._class_ids:
            raise ValueError(f'None of {target_names} exist in model {model_path}')

        self._bridge = CvBridge()
        self._publisher = self.create_publisher(YoloDetection, 'detected_objects', 10)
        self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)

        self.get_logger().info(
            f'Detecting {target_names} on {image_topic} (conf >= {self._confidence:.2f})')

    def _on_image(self, msg):
        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        result = self._model.predict(
            frame, conf=self._confidence, classes=self._class_ids, verbose=False)[0]

        for box in result.boxes:
            class_id = int(box.cls[0])
            x_min, y_min, x_max, y_max = (float(v) for v in box.xyxy[0].tolist())

            detection = YoloDetection()
            detection.header = msg.header
            detection.class_id = class_id
            detection.class_name = self._model.names[class_id]
            detection.confidence = float(box.conf[0])
            detection.xmin = x_min
            detection.ymin = y_min
            detection.xmax = x_max
            detection.ymax = y_max
            self._publisher.publish(detection)


def main(args=None):
    """Run the detection node."""
    rclpy.init(args=args)
    node = ObjectDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
