#!/usr/bin/env python3
"""
camera_node.py
──────────────
Purpose:
  Acts as a thin ROS 2 interface around the Gazebo camera plugin output.
  In simulation, the Gazebo camera plugin publishes directly to /camera/image_raw,
  so this node is primarily a relay / health-check node that:
    - Confirms image stream is alive
    - Optionally republishes with consistent QoS
    - Logs diagnostic info (frame rate, resolution)

  For a real robot, this node would interface with a physical USB/IP camera.

Subscriptions:
  /camera/image_raw (sensor_msgs/Image)

Publications:
  /camera/image_rect (sensor_msgs/Image)  — passthrough / rectified

Parameters:
  - input_topic  (str):  Source image topic       [default: /camera/image_raw]
  - output_topic (str):  Output image topic       [default: /camera/image_rect]
  - target_fps   (int):  Expected FPS for health  [default: 30]
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
import time


class CameraNode(Node):
    """Camera health monitor and image relay node."""

    def __init__(self):
        super().__init__("camera_node")

        # --- Declare parameters ---
        self.declare_parameter("input_topic", "/camera/image_raw")
        self.declare_parameter("output_topic", "/camera/image_rect")
        self.declare_parameter("target_fps", 30)

        input_topic = self.get_parameter("input_topic").get_parameter_value().string_value
        output_topic = self.get_parameter("output_topic").get_parameter_value().string_value
        self._target_fps = self.get_parameter("target_fps").get_parameter_value().integer_value

        # --- QoS for sensor data ---
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # --- Subscriber ---
        self._sub = self.create_subscription(
            Image,
            input_topic,
            self._image_callback,
            sensor_qos,
        )

        # --- Publisher ---
        self._pub = self.create_publisher(Image, output_topic, sensor_qos)

        # --- Diagnostics ---
        self._frame_count = 0
        self._last_log_time = time.time()
        self._log_interval = 5.0  # seconds

        self.get_logger().info(
            f"CameraNode started: {input_topic} → {output_topic} "
            f"(expected {self._target_fps} FPS)"
        )

    def _image_callback(self, msg: Image) -> None:
        """Relay image and track diagnostics."""
        # Republish
        self._pub.publish(msg)

        # Diagnostics
        self._frame_count += 1
        now = time.time()
        elapsed = now - self._last_log_time

        if elapsed >= self._log_interval:
            fps = self._frame_count / elapsed
            self.get_logger().info(
                f"Camera stream: {fps:.1f} FPS | "
                f"Resolution: {msg.width}x{msg.height} | "
                f"Encoding: {msg.encoding}"
            )

            if fps < self._target_fps * 0.5:
                self.get_logger().warn(
                    f"Camera FPS ({fps:.1f}) below 50% of target ({self._target_fps})"
                )

            self._frame_count = 0
            self._last_log_time = now


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("CameraNode shutting down.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
