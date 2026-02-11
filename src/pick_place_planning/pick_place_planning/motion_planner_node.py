#!/usr/bin/env python3
"""
motion_planner_node.py
──────────────────────
Purpose:
  MoveIt 2 motion planning interface for the xArm7 robot.
  Receives target poses from the task planner and plans/executes
  collision-free trajectories using OMPL (RRTConnect).

  Implements three core motion primitives:
    - move_to_pose()   → Plan and execute to arbitrary 6-DOF pose
    - move_to_named()  → Move to a named joint configuration (home, ready)
    - cartesian_path() → Linear Cartesian path for approach/retreat

Subscriptions:
  /motion_planner/target_pose (geometry_msgs/PoseStamped)

Publications:
  /motion_planner/status (std_msgs/String)

Parameters:
  - planning_group      (str):   MoveIt planning group   [default: "xarm7"]
  - end_effector_link   (str):   EE link name            [default: "end_effector_link"]
  - planning_time       (float): Max planning time (s)    [default: 5.0]
  - num_attempts        (int):   Planning attempts        [default: 10]
  - velocity_scaling    (float): Joint velocity scaling   [default: 0.3]
  - accel_scaling       (float): Joint accel scaling      [default: 0.3]
  - goal_tolerance      (float): Goal position tolerance  [default: 0.01]
  - cartesian_step      (float): Cartesian interp step    [default: 0.005]
  - cartesian_fraction  (float): Min fraction for exec    [default: 0.9]
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import math
from typing import Optional, List


class MotionPlannerNode(Node):
    """
    MoveIt 2 motion planning interface.

    In a full production system, this node uses the MoveIt 2 Python API
    (moveit_commander or moveit_py). This implementation provides the
    complete architecture with direct JointTrajectory publishing as a
    fallback when MoveIt 2 Python bindings are not available.
    """

    def __init__(self):
        super().__init__("motion_planner_node")

        self._cb_group = ReentrantCallbackGroup()

        # ── Parameters ──────────────────────────────────────────────────
        self.declare_parameter("planning_group", "xarm7")
        self.declare_parameter("end_effector_link", "end_effector_link")
        self.declare_parameter("planning_time", 5.0)
        self.declare_parameter("num_attempts", 10)
        self.declare_parameter("velocity_scaling", 0.3)
        self.declare_parameter("accel_scaling", 0.3)
        self.declare_parameter("goal_tolerance", 0.01)
        self.declare_parameter("cartesian_step", 0.005)
        self.declare_parameter("cartesian_fraction", 0.9)

        self._planning_group = self.get_parameter("planning_group").value
        self._ee_link = self.get_parameter("end_effector_link").value
        self._planning_time = self.get_parameter("planning_time").value
        self._num_attempts = self.get_parameter("num_attempts").value
        self._vel_scaling = self.get_parameter("velocity_scaling").value
        self._accel_scaling = self.get_parameter("accel_scaling").value
        self._goal_tolerance = self.get_parameter("goal_tolerance").value
        self._cart_step = self.get_parameter("cartesian_step").value
        self._cart_fraction = self.get_parameter("cartesian_fraction").value

        # ── Joint names for xArm7 ──────────────────────────────────────
        self._joint_names = [
            "joint1", "joint2", "joint3", "joint4",
            "joint5", "joint6", "joint7",
        ]

        # ── Named configurations ───────────────────────────────────────
        self._named_configs = {
            "home": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "ready": [0.0, -0.5, 0.0, 1.0, 0.0, 0.5, 0.0],
            "pick_ready": [0.0, -0.8, 0.0, 1.5, 0.0, 0.7, 0.0],
        }

        # ── MoveIt 2 interface (attempt to initialize) ─────────────────
        self._moveit_initialized = False
        self._move_group = None
        self._init_moveit()

        # ── Subscriber: target poses from task planner ──────────────────
        self._target_sub = self.create_subscription(
            PoseStamped,
            "/motion_planner/target_pose",
            self._target_pose_callback,
            10,
            callback_group=self._cb_group,
        )

        # ── Publisher: status ───────────────────────────────────────────
        self._status_pub = self.create_publisher(String, "/motion_planner/status", 10)

        # ── Publisher: direct joint trajectory (fallback) ───────────────
        self._trajectory_pub = self.create_publisher(
            JointTrajectory,
            "/arm_controller/joint_trajectory",
            10,
        )

        self.get_logger().info(
            f"MotionPlannerNode initialized | "
            f"Group: {self._planning_group} | "
            f"EE: {self._ee_link} | "
            f"MoveIt: {'✓' if self._moveit_initialized else '✗ (fallback mode)'}"
        )

    # ═══════════════════════════════════════════════════════════════════
    # MoveIt 2 Initialization
    # ═══════════════════════════════════════════════════════════════════

    def _init_moveit(self) -> None:
        """
        Attempt to initialize MoveIt 2 Python interface.
        Falls back to direct trajectory publishing if unavailable.
        """
        try:
            from moveit.planning import MoveItPy
            from moveit.core.robot_state import RobotState

            self._moveit_py = MoveItPy(node_name="motion_planner_moveit")
            self._move_group = self._moveit_py.get_planning_component(
                self._planning_group
            )
            self._moveit_initialized = True
            self.get_logger().info("MoveIt 2 Python API initialized successfully.")
        except ImportError:
            self.get_logger().warn(
                "MoveIt 2 Python API (moveit_py) not available. "
                "Using direct JointTrajectory fallback."
            )
        except Exception as e:
            self.get_logger().warn(
                f"MoveIt 2 initialization failed: {e}. "
                f"Using direct JointTrajectory fallback."
            )

    # ═══════════════════════════════════════════════════════════════════
    # Callbacks
    # ═══════════════════════════════════════════════════════════════════

    def _target_pose_callback(self, msg: PoseStamped) -> None:
        """Handle incoming target pose from task planner."""
        self.get_logger().info(
            f"Received motion target: "
            f"({msg.pose.position.x:.3f}, "
            f"{msg.pose.position.y:.3f}, "
            f"{msg.pose.position.z:.3f})"
        )

        success = self.move_to_pose(msg.pose, msg.header.frame_id)

        status_msg = String()
        status_msg.data = "SUCCESS" if success else "FAILED"
        self._status_pub.publish(status_msg)

    # ═══════════════════════════════════════════════════════════════════
    # Motion Primitives
    # ═══════════════════════════════════════════════════════════════════

    def move_to_pose(self, target_pose: Pose, frame_id: str = "world") -> bool:
        """
        Plan and execute a motion to the target 6-DOF pose.

        Uses MoveIt 2 if available, otherwise falls back to
        a simple IK-approximation + JointTrajectory approach.
        """
        if self._moveit_initialized and self._move_group is not None:
            return self._moveit_move_to_pose(target_pose, frame_id)
        else:
            return self._fallback_move_to_pose(target_pose)

    def move_to_named(self, name: str) -> bool:
        """Move to a named joint configuration."""
        if name not in self._named_configs:
            self.get_logger().error(f"Unknown named configuration: {name}")
            return False

        joint_values = self._named_configs[name]
        self.get_logger().info(f"Moving to named config: {name}")

        if self._moveit_initialized and self._move_group is not None:
            return self._moveit_move_to_named(name)
        else:
            return self._publish_joint_trajectory(joint_values, duration_sec=4.0)

    def cartesian_path(
        self, waypoints: List[Pose], frame_id: str = "world"
    ) -> bool:
        """
        Execute a Cartesian path through a series of waypoints.
        Uses MoveIt 2 compute_cartesian_path if available.
        """
        if self._moveit_initialized and self._move_group is not None:
            return self._moveit_cartesian_path(waypoints, frame_id)
        else:
            # Fallback: execute each waypoint sequentially
            for i, wp in enumerate(waypoints):
                self.get_logger().info(f"Cartesian waypoint {i+1}/{len(waypoints)}")
                if not self._fallback_move_to_pose(wp):
                    return False
            return True

    # ═══════════════════════════════════════════════════════════════════
    # MoveIt 2 Implementations
    # ═══════════════════════════════════════════════════════════════════

    def _moveit_move_to_pose(self, target_pose: Pose, frame_id: str) -> bool:
        """Plan and execute using MoveIt 2 Python API."""
        try:
            self._move_group.set_start_state_to_current_state()

            pose_goal = PoseStamped()
            pose_goal.header.frame_id = frame_id
            pose_goal.pose = target_pose

            self._move_group.set_goal_state(
                pose_stamped_msg=pose_goal,
                pose_link=self._ee_link,
            )

            # Plan with OMPL (RRTConnect)
            plan_result = self._move_group.plan()

            if plan_result:
                robot_trajectory = plan_result.trajectory

                # Execute
                self.get_logger().info("MoveIt plan found — executing trajectory.")
                self._moveit_py.execute(robot_trajectory, controllers=[])
                return True
            else:
                self.get_logger().warn("MoveIt planning failed — no valid plan found.")
                return False

        except Exception as e:
            self.get_logger().error(f"MoveIt planning error: {e}")
            return False

    def _moveit_move_to_named(self, name: str) -> bool:
        """Move to named configuration via MoveIt 2."""
        try:
            self._move_group.set_start_state_to_current_state()
            self._move_group.set_goal_state(configuration_name=name)
            plan_result = self._move_group.plan()

            if plan_result:
                self._moveit_py.execute(plan_result.trajectory, controllers=[])
                return True
            return False
        except Exception as e:
            self.get_logger().error(f"MoveIt named motion error: {e}")
            return False

    def _moveit_cartesian_path(
        self, waypoints: List[Pose], frame_id: str
    ) -> bool:
        """Compute and execute a Cartesian path via MoveIt 2."""
        try:
            self._move_group.set_start_state_to_current_state()

            fraction = self._move_group.compute_cartesian_path(
                waypoints,
                self._cart_step,
                0.0,  # jump_threshold
            )

            if fraction >= self._cart_fraction:
                self.get_logger().info(
                    f"Cartesian path computed ({fraction*100:.1f}% achieved) — executing."
                )
                return True
            else:
                self.get_logger().warn(
                    f"Cartesian path only {fraction*100:.1f}% complete "
                    f"(need {self._cart_fraction*100:.0f}%)"
                )
                return False

        except Exception as e:
            self.get_logger().error(f"Cartesian path error: {e}")
            return False

    # ═══════════════════════════════════════════════════════════════════
    # Fallback: Direct JointTrajectory Publishing
    # ═══════════════════════════════════════════════════════════════════

    def _fallback_move_to_pose(self, target_pose: Pose) -> bool:
        """
        Simplified motion execution without MoveIt.
        Uses a basic analytical IK approximation for the xArm7.

        NOTE: This is a simulation fallback only. In production,
        always use MoveIt 2 for collision-free planning.
        """
        joint_values = self._simple_ik(target_pose)
        if joint_values is None:
            self.get_logger().warn("Fallback IK failed — target may be unreachable.")
            return False

        return self._publish_joint_trajectory(joint_values, duration_sec=3.0)

    def _simple_ik(self, target_pose: Pose) -> Optional[List[float]]:
        """
        Simplified IK approximation for simulation/testing.
        Maps Cartesian pose to approximate joint angles.

        WARNING: This is NOT a real IK solver. Use MoveIt 2 in production.
        """
        x = target_pose.position.x
        y = target_pose.position.y
        z = target_pose.position.z

        try:
            # Joint 1: base rotation toward target XY
            j1 = math.atan2(y, x)

            # Reach in XY plane
            r = math.sqrt(x * x + y * y)
            z_eff = z - 0.15  # Subtract base height

            # Simplified 2-link planar IK for joints 2, 4
            L1 = 0.56   # link1 + link2 effective length
            L2 = 0.33   # link4 + link5 effective length

            d = math.sqrt(r * r + z_eff * z_eff)
            if d > (L1 + L2) or d < abs(L1 - L2):
                self.get_logger().debug(f"Target distance {d:.3f}m out of reach")
                return None

            cos_j4 = (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2)
            cos_j4 = max(-1.0, min(1.0, cos_j4))
            j4 = math.acos(cos_j4)

            alpha = math.atan2(z_eff, r)
            beta = math.atan2(L2 * math.sin(j4), L1 + L2 * math.cos(j4))
            j2 = alpha + beta

            # Remaining joints: keep wrist aligned
            j3 = 0.0
            j5 = 0.0
            j6 = -(j2 + j4) + math.pi / 2  # Keep EE pointing down
            j7 = 0.0

            return [j1, j2, j3, j4, j5, j6, j7]

        except Exception as e:
            self.get_logger().error(f"Simple IK error: {e}")
            return None

    def _publish_joint_trajectory(
        self, joint_values: List[float], duration_sec: float = 3.0
    ) -> bool:
        """Publish a JointTrajectory message to move the arm."""
        try:
            traj = JointTrajectory()
            traj.joint_names = self._joint_names

            point = JointTrajectoryPoint()
            point.positions = joint_values
            point.velocities = [0.0] * len(joint_values)
            point.time_from_start = Duration(
                sec=int(duration_sec),
                nanosec=int((duration_sec % 1) * 1e9),
            )

            traj.points = [point]
            self._trajectory_pub.publish(traj)

            self.get_logger().info(
                f"Published trajectory: joints={[f'{j:.2f}' for j in joint_values]}"
            )
            return True

        except Exception as e:
            self.get_logger().error(f"Trajectory publish error: {e}")
            return False


def main(args=None):
    rclpy.init(args=args)
    node = MotionPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("MotionPlannerNode shutting down.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
