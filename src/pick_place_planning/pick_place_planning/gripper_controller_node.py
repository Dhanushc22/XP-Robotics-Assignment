#!/usr/bin/env python3
"""
gripper_controller_node.py
──────────────────────────
Purpose:
  Controls the xArm7 parallel gripper by publishing to the gripper
  joint trajectory controller. Provides ROS 2 services for open/close.

Services:
  /gripper/open   (std_srvs/Trigger) — Open the gripper fully
  /gripper/close  (std_srvs/Trigger) — Close the gripper for grasping

Publications:
  /gripper_controller/joint_trajectory (trajectory_msgs/JointTrajectory)

Parameters:
  - open_position    (float): Finger joint position when open   [default: 0.04]
  - close_position   (float): Finger joint position when closed [default: 0.0]
  - grasp_force      (float): Target grasping force (N)         [default: 5.0]
  - move_duration    (float): Gripper motion duration (s)       [default: 1.0]
  - finger_joint     (str):   Joint name to control             [default: "left_finger_joint"]
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class GripperControllerNode(Node):
    """Parallel gripper controller providing open/close services."""

    def __init__(self):
        super().__init__("gripper_controller_node")

        self._cb_group = ReentrantCallbackGroup()

        # ── Parameters ──────────────────────────────────────────────────
        self.declare_parameter("open_position", 0.04)
        self.declare_parameter("close_position", 0.0)
        self.declare_parameter("grasp_force", 5.0)
        self.declare_parameter("move_duration", 1.0)
        self.declare_parameter("finger_joint", "left_finger_joint")

        self._open_pos = self.get_parameter("open_position").value
        self._close_pos = self.get_parameter("close_position").value
        self._grasp_force = self.get_parameter("grasp_force").value
        self._move_duration = self.get_parameter("move_duration").value
        self._finger_joint = self.get_parameter("finger_joint").value

        # ── State ───────────────────────────────────────────────────────
        self._is_open = False
        self._current_position = self._close_pos

        # ── Services ────────────────────────────────────────────────────
        self._open_srv = self.create_service(
            Trigger,
            "/gripper/open",
            self._open_callback,
            callback_group=self._cb_group,
        )

        self._close_srv = self.create_service(
            Trigger,
            "/gripper/close",
            self._close_callback,
            callback_group=self._cb_group,
        )

        # ── Publisher: gripper trajectory ────────────────────────────────
        self._traj_pub = self.create_publisher(
            JointTrajectory,
            "/gripper_controller/joint_trajectory",
            10,
        )

        self.get_logger().info(
            f"GripperControllerNode initialized | "
            f"Joint: {self._finger_joint} | "
            f"Open: {self._open_pos:.3f} | "
            f"Close: {self._close_pos:.3f}"
        )

    # ═══════════════════════════════════════════════════════════════════
    # Service Callbacks
    # ═══════════════════════════════════════════════════════════════════

    def _open_callback(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Handle gripper open request."""
        self.get_logger().info("Gripper OPEN requested")

        success = self._move_gripper(self._open_pos)

        if success:
            self._is_open = True
            self._current_position = self._open_pos
            response.success = True
            response.message = "Gripper opened successfully"
            self.get_logger().info("  ✓ Gripper OPENED")
        else:
            response.success = False
            response.message = "Failed to open gripper"
            self.get_logger().error("  ✗ Gripper open FAILED")

        return response

    def _close_callback(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Handle gripper close request."""
        self.get_logger().info("Gripper CLOSE requested")

        success = self._move_gripper(self._close_pos)

        if success:
            self._is_open = False
            self._current_position = self._close_pos
            response.success = True
            response.message = "Gripper closed successfully"
            self.get_logger().info("  ✓ Gripper CLOSED")
        else:
            response.success = False
            response.message = "Failed to close gripper"
            self.get_logger().error("  ✗ Gripper close FAILED")

        return response

    # ═══════════════════════════════════════════════════════════════════
    # Gripper Control
    # ═══════════════════════════════════════════════════════════════════

    def _move_gripper(self, target_position: float) -> bool:
        """
        Publish a JointTrajectory to move the gripper to target position.

        The right finger is mimic-linked to the left finger in the URDF,
        so we only need to command the left_finger_joint.
        """
        try:
            traj = JointTrajectory()
            traj.joint_names = [self._finger_joint]

            point = JointTrajectoryPoint()
            point.positions = [target_position]
            point.velocities = [0.0]
            point.effort = [self._grasp_force]

            duration_sec = int(self._move_duration)
            duration_nsec = int((self._move_duration % 1) * 1e9)
            point.time_from_start = Duration(sec=duration_sec, nanosec=duration_nsec)

            traj.points = [point]
            self._traj_pub.publish(traj)

            self.get_logger().debug(
                f"Gripper trajectory published: "
                f"{self._finger_joint} → {target_position:.3f} "
                f"(duration: {self._move_duration:.1f}s)"
            )
            return True

        except Exception as e:
            self.get_logger().error(f"Gripper trajectory publish error: {e}")
            return False


def main(args=None):
    rclpy.init(args=args)
    node = GripperControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("GripperControllerNode shutting down.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
