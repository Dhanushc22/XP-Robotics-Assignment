#!/usr/bin/env python3
"""
tf_broadcaster.py
─────────────────
Purpose:
  Subscribes to /object_pose (PoseStamped in camera_optical_frame) and:
    1. Broadcasts a TF transform: camera_optical_frame → object_frame
    2. Uses tf2 to look up the transform from world → object_frame
    3. Publishes the object pose in the world/base_link frame to /object_pose_world

  This bridges the perception output (camera frame) to the planning input (world frame).

Subscriptions:
  /object_pose (geometry_msgs/PoseStamped)

Publications:
  /object_pose_world (geometry_msgs/PoseStamped)  — pose in world frame

TF Broadcasts:
  camera_optical_frame → object_frame (dynamic)

Parameters:
  - world_frame       (str):   Target frame for transform   [default: "world"]
  - tf_timeout        (float): TF lookup timeout (seconds)  [default: 1.0]
  - publish_rate      (float): Min interval between pubs    [default: 0.1]
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
from tf2_geometry_msgs import do_transform_pose_stamped
import time as pytime


class ObjectTFBroadcaster(Node):
    """Broadcasts object TF and transforms pose from camera to world frame."""

    def __init__(self):
        super().__init__("tf_broadcaster")

        # ── Parameters ──────────────────────────────────────────────────
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("tf_timeout", 1.0)
        self.declare_parameter("publish_rate", 0.1)

        self._world_frame = (
            self.get_parameter("world_frame").get_parameter_value().string_value
        )
        self._tf_timeout = (
            self.get_parameter("tf_timeout").get_parameter_value().double_value
        )
        self._min_interval = (
            self.get_parameter("publish_rate").get_parameter_value().double_value
        )

        # ── TF2 ─────────────────────────────────────────────────────────
        self._tf_broadcaster = TransformBroadcaster(self)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ── Subscriber ──────────────────────────────────────────────────
        self._pose_sub = self.create_subscription(
            PoseStamped,
            "/object_pose",
            self._pose_callback,
            10,
        )

        # ── Publisher ───────────────────────────────────────────────────
        self._world_pose_pub = self.create_publisher(
            PoseStamped, "/object_pose_world", 10
        )

        # ── Rate limiting ───────────────────────────────────────────────
        self._last_publish_time = 0.0

        self.get_logger().info(
            f"ObjectTFBroadcaster started: "
            f"camera_optical_frame → object_frame → {self._world_frame}"
        )

    def _pose_callback(self, msg: PoseStamped) -> None:
        """Handle incoming object pose from perception node."""
        now = pytime.time()
        if now - self._last_publish_time < self._min_interval:
            return
        self._last_publish_time = now

        # 1. Broadcast TF: camera_optical_frame → object_frame
        self._broadcast_object_tf(msg)

        # 2. Transform pose to world frame
        self._publish_world_pose(msg)

    def _broadcast_object_tf(self, pose_msg: PoseStamped) -> None:
        """Broadcast the object's position as a TF frame."""
        t = TransformStamped()
        t.header.stamp = pose_msg.header.stamp
        t.header.frame_id = pose_msg.header.frame_id  # camera_optical_frame
        t.child_frame_id = "object_frame"

        t.transform.translation.x = pose_msg.pose.position.x
        t.transform.translation.y = pose_msg.pose.position.y
        t.transform.translation.z = pose_msg.pose.position.z

        t.transform.rotation.x = pose_msg.pose.orientation.x
        t.transform.rotation.y = pose_msg.pose.orientation.y
        t.transform.rotation.z = pose_msg.pose.orientation.z
        t.transform.rotation.w = pose_msg.pose.orientation.w

        self._tf_broadcaster.sendTransform(t)

    def _publish_world_pose(self, pose_msg: PoseStamped) -> None:
        """Look up TF to transform object pose into the world frame."""
        try:
            # Look up transform from camera frame to world frame
            transform = self._tf_buffer.lookup_transform(
                self._world_frame,
                pose_msg.header.frame_id,
                Time(),  # Use latest available
                timeout=rclpy.duration.Duration(seconds=self._tf_timeout),
            )

            # Apply transform
            world_pose = do_transform_pose_stamped(pose_msg, transform)
            world_pose.header.frame_id = self._world_frame

            self._world_pose_pub.publish(world_pose)

            self.get_logger().debug(
                f"Object in world frame: "
                f"({world_pose.pose.position.x:.3f}, "
                f"{world_pose.pose.position.y:.3f}, "
                f"{world_pose.pose.position.z:.3f})"
            )

        except Exception as e:
            self.get_logger().warn(
                f"TF lookup failed ({pose_msg.header.frame_id} → {self._world_frame}): {e}",
                throttle_duration_sec=5.0,
            )


def main(args=None):
    rclpy.init(args=args)
    node = ObjectTFBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("ObjectTFBroadcaster shutting down.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
