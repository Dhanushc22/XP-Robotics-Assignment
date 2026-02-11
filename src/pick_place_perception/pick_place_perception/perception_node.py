#!/usr/bin/env python3
"""
perception_node.py
──────────────────
Purpose:
  Detects a red cube on the table using OpenCV HSV color segmentation.
  Estimates the 3D pose of the detected object in the camera frame,
  then publishes a PoseStamped message on /object_pose.

Pipeline:
  1. Subscribe to /camera/image_raw
  2. Convert ROS Image → OpenCV BGR via cv_bridge
  3. Convert BGR → HSV
  4. Apply red color mask (two ranges for hue wrap-around)
  5. Find contours → largest contour = cube
  6. Compute centroid in pixel coordinates
  7. Estimate 3D position using pinhole camera model + known object height
  8. Publish geometry_msgs/PoseStamped in camera_optical_frame

Subscriptions:
  /camera/image_raw (sensor_msgs/Image)

Publications:
  /object_pose (geometry_msgs/PoseStamped)
  /perception/debug_image (sensor_msgs/Image)  — annotated debug view

Parameters:
  - hsv_lower_1     (list[int]):  Lower HSV bound range 1   [default: [0, 120, 70]]
  - hsv_upper_1     (list[int]):  Upper HSV bound range 1   [default: [10, 255, 255]]
  - hsv_lower_2     (list[int]):  Lower HSV bound range 2   [default: [170, 120, 70]]
  - hsv_upper_2     (list[int]):  Upper HSV bound range 2   [default: [180, 255, 255]]
  - min_contour_area (int):       Minimum detection area    [default: 100]
  - camera_fx        (float):     Focal length X (pixels)   [default: 554.26]
  - camera_fy        (float):     Focal length Y (pixels)   [default: 554.26]
  - camera_cx        (float):     Principal point X         [default: 320.0]
  - camera_cy        (float):     Principal point Y         [default: 240.0]
  - object_real_size (float):     Known object size (m)     [default: 0.04]
  - assumed_depth    (float):     Fallback depth (m)        [default: 0.5]
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
from typing import Optional, Tuple


class PerceptionNode(Node):
    """Detects a red cube via HSV segmentation and estimates its 3D pose."""

    def __init__(self):
        super().__init__("perception_node")

        # ── Parameters ──────────────────────────────────────────────────
        self.declare_parameter("hsv_lower_1", [0, 120, 70])
        self.declare_parameter("hsv_upper_1", [10, 255, 255])
        self.declare_parameter("hsv_lower_2", [170, 120, 70])
        self.declare_parameter("hsv_upper_2", [180, 255, 255])
        self.declare_parameter("min_contour_area", 100)
        self.declare_parameter("camera_fx", 554.26)
        self.declare_parameter("camera_fy", 554.26)
        self.declare_parameter("camera_cx", 320.0)
        self.declare_parameter("camera_cy", 240.0)
        self.declare_parameter("object_real_size", 0.04)
        self.declare_parameter("assumed_depth", 0.5)

        self._load_parameters()

        # ── CV Bridge ───────────────────────────────────────────────────
        self._bridge = CvBridge()

        # ── QoS ─────────────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # ── Subscriber ─────────────────────────────────────────────────
        self._image_sub = self.create_subscription(
            Image,
            "/camera/image_raw",
            self._image_callback,
            sensor_qos,
        )

        # ── Publishers ──────────────────────────────────────────────────
        self._pose_pub = self.create_publisher(PoseStamped, "/object_pose", 10)
        self._debug_pub = self.create_publisher(Image, "/perception/debug_image", 5)

        # ── State ───────────────────────────────────────────────────────
        self._detection_count = 0

        self.get_logger().info("PerceptionNode initialized — waiting for camera images.")

    def _load_parameters(self) -> None:
        """Load all parameters from the parameter server."""
        self._hsv_lower_1 = np.array(
            self.get_parameter("hsv_lower_1").get_parameter_value().integer_array_value,
            dtype=np.uint8,
        )
        self._hsv_upper_1 = np.array(
            self.get_parameter("hsv_upper_1").get_parameter_value().integer_array_value,
            dtype=np.uint8,
        )
        self._hsv_lower_2 = np.array(
            self.get_parameter("hsv_lower_2").get_parameter_value().integer_array_value,
            dtype=np.uint8,
        )
        self._hsv_upper_2 = np.array(
            self.get_parameter("hsv_upper_2").get_parameter_value().integer_array_value,
            dtype=np.uint8,
        )
        self._min_contour_area = (
            self.get_parameter("min_contour_area").get_parameter_value().integer_value
        )
        self._fx = self.get_parameter("camera_fx").get_parameter_value().double_value
        self._fy = self.get_parameter("camera_fy").get_parameter_value().double_value
        self._cx = self.get_parameter("camera_cx").get_parameter_value().double_value
        self._cy = self.get_parameter("camera_cy").get_parameter_value().double_value
        self._object_real_size = (
            self.get_parameter("object_real_size").get_parameter_value().double_value
        )
        self._assumed_depth = (
            self.get_parameter("assumed_depth").get_parameter_value().double_value
        )

    def _image_callback(self, msg: Image) -> None:
        """Process incoming camera image for red cube detection."""
        try:
            cv_image = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"cv_bridge conversion failed: {e}")
            return

        detection = self._detect_red_cube(cv_image)

        if detection is not None:
            centroid, contour, mask = detection
            depth = self._estimate_depth(contour)
            pose_3d = self._pixel_to_3d(centroid, depth)

            # Publish PoseStamped
            pose_msg = PoseStamped()
            pose_msg.header.stamp = msg.header.stamp
            pose_msg.header.frame_id = "camera_optical_frame"
            pose_msg.pose.position.x = pose_3d[0]
            pose_msg.pose.position.y = pose_3d[1]
            pose_msg.pose.position.z = pose_3d[2]
            # Orientation: assume axis-aligned (no rotation estimation)
            pose_msg.pose.orientation.w = 1.0
            pose_msg.pose.orientation.x = 0.0
            pose_msg.pose.orientation.y = 0.0
            pose_msg.pose.orientation.z = 0.0

            self._pose_pub.publish(pose_msg)
            self._detection_count += 1

            if self._detection_count % 30 == 1:
                self.get_logger().info(
                    f"Object detected #{self._detection_count}: "
                    f"pixel=({centroid[0]:.0f}, {centroid[1]:.0f}), "
                    f"3D=({pose_3d[0]:.3f}, {pose_3d[1]:.3f}, {pose_3d[2]:.3f})m"
                )

            # Publish debug image
            self._publish_debug_image(cv_image, centroid, contour, msg.header)

    def _detect_red_cube(
        self, image: np.ndarray
    ) -> Optional[Tuple[Tuple[float, float], np.ndarray, np.ndarray]]:
        """
        Detect the red cube using HSV color segmentation.

        Returns:
            Tuple of (centroid_xy, contour, mask) or None if not detected.
        """
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # Red wraps around hue=0/180, so we use two ranges
        mask1 = cv2.inRange(hsv, self._hsv_lower_1, self._hsv_upper_1)
        mask2 = cv2.inRange(hsv, self._hsv_lower_2, self._hsv_upper_2)
        mask = cv2.bitwise_or(mask1, mask2)

        # Morphological cleanup
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            return None

        # Filter by minimum area and select largest
        valid_contours = [c for c in contours if cv2.contourArea(c) >= self._min_contour_area]
        if not valid_contours:
            return None

        largest = max(valid_contours, key=cv2.contourArea)

        # Compute centroid using moments
        moments = cv2.moments(largest)
        if moments["m00"] == 0:
            return None

        cx = moments["m10"] / moments["m00"]
        cy = moments["m01"] / moments["m00"]

        return (cx, cy), largest, mask

    def _estimate_depth(self, contour: np.ndarray) -> float:
        """
        Estimate depth to the object using apparent size in the image.
        Uses the pinhole camera model:  depth = (real_size * focal_length) / pixel_size

        Falls back to assumed_depth if estimation is unreliable.
        """
        try:
            _, (w, h), _ = cv2.minAreaRect(contour)
            pixel_size = max(w, h)

            if pixel_size < 5:
                return self._assumed_depth

            depth = (self._object_real_size * self._fx) / pixel_size
            # Sanity check — object should be between 0.1m and 2.0m
            if 0.1 < depth < 2.0:
                return depth
        except Exception:
            pass

        return self._assumed_depth

    def _pixel_to_3d(
        self, centroid: Tuple[float, float], depth: float
    ) -> Tuple[float, float, float]:
        """
        Convert pixel coordinates + depth to 3D position in camera optical frame.

        Camera optical frame convention:
          X → right, Y → down, Z → forward (into scene)
        """
        u, v = centroid
        x = (u - self._cx) * depth / self._fx
        y = (v - self._cy) * depth / self._fy
        z = depth
        return (x, y, z)

    def _publish_debug_image(
        self,
        image: np.ndarray,
        centroid: Tuple[float, float],
        contour: np.ndarray,
        header,
    ) -> None:
        """Publish an annotated debug image showing the detection."""
        debug = image.copy()

        # Draw contour
        cv2.drawContours(debug, [contour], -1, (0, 255, 0), 2)

        # Draw centroid
        cx, cy = int(centroid[0]), int(centroid[1])
        cv2.circle(debug, (cx, cy), 6, (0, 0, 255), -1)
        cv2.circle(debug, (cx, cy), 10, (0, 255, 255), 2)

        # Label
        cv2.putText(
            debug,
            f"Cube ({cx}, {cy})",
            (cx + 15, cy - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            2,
        )

        try:
            debug_msg = self._bridge.cv2_to_imgmsg(debug, encoding="bgr8")
            debug_msg.header = header
            self._debug_pub.publish(debug_msg)
        except Exception as e:
            self.get_logger().error(f"Debug image publish failed: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("PerceptionNode shutting down.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
