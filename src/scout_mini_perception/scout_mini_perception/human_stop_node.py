#!/usr/bin/env python3
"""
Hold the robot still while a person is inside the forward stop zone.

The node publishes zero velocity on a high-priority twist_mux input only while
the stop is latched. Otherwise it stays silent, so navigation keeps control.
"""

import math
from typing import Optional

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from scout_mini_perception.safety_logic import StopController, in_stop_zone
from scout_object_detector.msg import YoloDetection

MIN_VALID_DEPTH_PIXELS = 20


class HumanStopNode(Node):
    """Stop the robot when a detected person is inside the forward stop zone."""

    def __init__(self):
        """Declare parameters and wire up subscriptions and the control timer."""
        super().__init__('human_stop')

        self.declare_parameter('detection_topic', 'detected_objects')
        self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('cmd_vel_topic', 'safety/cmd_vel')
        self.declare_parameter('target_class', 'person')
        self.declare_parameter('corridor_half_angle', math.radians(30.0))
        self.declare_parameter('stop_distance', 1.5)
        self.declare_parameter('hold_time', 2.0)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('depth_scale', 0.001)  # RealSense 16UC1 depth is in mm
        self.declare_parameter('depth_min', 0.3)
        self.declare_parameter('depth_max', 5.0)
        self.declare_parameter('roi_fraction', 0.5)  # central part of the box used for depth

        get = self.get_parameter
        self._target_class = get('target_class').value
        self._corridor = get('corridor_half_angle').value
        self._stop_distance = get('stop_distance').value
        self._depth_scale = get('depth_scale').value
        self._depth_min = get('depth_min').value
        self._depth_max = get('depth_max').value
        self._roi_fraction = get('roi_fraction').value
        self._controller = StopController(get('hold_time').value)

        self._bridge = CvBridge()
        self._depth: Optional[np.ndarray] = None
        self._fx: Optional[float] = None
        self._cx: Optional[float] = None
        self._stopped = False

        self._cmd_pub = self.create_publisher(Twist, get('cmd_vel_topic').value, 10)
        self.create_subscription(
            YoloDetection, get('detection_topic').value, self._on_detection, 10)
        self.create_subscription(
            Image, get('depth_topic').value, self._on_depth, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, get('camera_info_topic').value, self._on_camera_info,
            qos_profile_sensor_data)
        self.create_timer(1.0 / get('control_rate').value, self._on_control_tick)
        self.get_logger().info('Human stop node ready')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_camera_info(self, msg: CameraInfo) -> None:
        # Intrinsics K = [fx 0 cx; 0 fy cy; 0 0 1], row-major.
        self._fx = msg.k[0]
        self._cx = msg.k[2]

    def _on_depth(self, msg: Image) -> None:
        if msg.encoding != '16UC1':
            self.get_logger().warn(f'Expected 16UC1 depth, got {msg.encoding}',
                                   throttle_duration_sec=5.0)
            return
        self._depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    def _on_detection(self, msg: YoloDetection) -> None:
        if msg.class_name != self._target_class or self._fx is None:
            return

        # Positive bearing means the person is left of the image centre.
        centre_u = 0.5 * (msg.xmin + msg.xmax)
        bearing = math.atan2(self._cx - centre_u, self._fx)
        distance = self._median_depth(msg.xmin, msg.ymin, msg.xmax, msg.ymax)

        if in_stop_zone(bearing, distance, self._corridor, self._stop_distance):
            self._controller.observe(self._now(), True)

    def _median_depth(self, xmin: float, ymin: float, xmax: float, ymax: float) -> Optional[float]:
        if self._depth is None:
            return None

        height, width = self._depth.shape
        cx = 0.5 * (xmin + xmax)
        cy = 0.5 * (ymin + ymax)
        half_w = 0.5 * (xmax - xmin) * self._roi_fraction
        half_h = 0.5 * (ymax - ymin) * self._roi_fraction
        x0, x1 = max(0, int(cx - half_w)), min(width, int(cx + half_w) + 1)
        y0, y1 = max(0, int(cy - half_h)), min(height, int(cy + half_h) + 1)
        if x1 <= x0 or y1 <= y0:
            return None

        patch = self._depth[y0:y1, x0:x1].astype(np.float32) * self._depth_scale
        valid = patch[(patch >= self._depth_min) & (patch <= self._depth_max)]
        if valid.size < MIN_VALID_DEPTH_PIXELS:
            return None
        return float(np.median(valid))

    def _on_control_tick(self) -> None:
        stopped = self._controller.stopped(self._now())
        if stopped != self._stopped:
            message = 'Person in stop zone: holding still' if stopped else 'Stop released'
            self.get_logger().info(message)
            self._stopped = stopped

        if stopped:
            self._cmd_pub.publish(Twist())


def main(args=None):
    """Run the human stop node."""
    rclpy.init(args=args)
    node = HumanStopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
