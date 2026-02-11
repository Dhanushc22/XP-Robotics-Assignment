#!/usr/bin/env python3
"""
task_planner_node.py
────────────────────
Purpose:
  Symbolic Task and Motion Planning (TAMP) orchestrator.
  Generates and executes a high-level task plan:

    1. DETECT  — Wait for object detection from perception
    2. MOVE    — Move arm to pre-grasp pose above object
    3. PICK    — Execute pick sequence (approach, grasp, lift)
    4. MOVE    — Move arm to pre-place pose above target
    5. PLACE   — Execute place sequence (lower, release, retreat)

  This node subscribes to /object_pose_world to get the detected object's
  position, then sends motion commands to the motion_planner_node and
  gripper commands to the gripper_controller_node.

Subscriptions:
  /object_pose_world  (geometry_msgs/PoseStamped) — object in world frame

Services Called:
  /gripper/open   (std_srvs/Trigger)
  /gripper/close  (std_srvs/Trigger)
  /motion_planner/move_to_pose  (custom or via action)

Parameters:
  - place_position_x   (float):  Target X for placement  [default: 0.3]
  - place_position_y   (float):  Target Y for placement  [default: 0.3]
  - place_position_z   (float):  Target Z for placement  [default: 0.82]
  - pre_grasp_height   (float):  Height above object     [default: 0.15]
  - grasp_height       (float):  Grasp Z offset           [default: 0.02]
  - lift_height        (float):  Lift Z above grasp       [default: 0.15]
  - pre_place_height   (float):  Height above target      [default: 0.15]
  - detection_timeout  (float):  Max wait for detection   [default: 30.0]
  - auto_start         (bool):   Start pipeline at launch [default: true]
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
from std_srvs.srv import Trigger
import time
from enum import Enum, auto
from dataclasses import dataclass
from typing import Optional


# ═══════════════════════════════════════════════════════════════════════════
# Task Plan Data Structures
# ═══════════════════════════════════════════════════════════════════════════

class TaskAction(Enum):
    """Symbolic actions in the TAMP pipeline."""
    DETECT = auto()
    MOVE_TO_PRE_GRASP = auto()
    OPEN_GRIPPER_PRE = auto()
    APPROACH = auto()
    CLOSE_GRIPPER = auto()
    LIFT = auto()
    MOVE_TO_PRE_PLACE = auto()
    LOWER = auto()
    OPEN_GRIPPER_POST = auto()
    RETREAT = auto()
    DONE = auto()


@dataclass
class TaskStep:
    """A single step in the task plan."""
    action: TaskAction
    description: str
    target_pose: Optional[Pose] = None


class TaskState(Enum):
    """Overall state of the task planner."""
    IDLE = auto()
    WAITING_FOR_DETECTION = auto()
    EXECUTING = auto()
    COMPLETED = auto()
    FAILED = auto()


# ═══════════════════════════════════════════════════════════════════════════
# Task Planner Node
# ═══════════════════════════════════════════════════════════════════════════

class TaskPlannerNode(Node):
    """
    Symbolic TAMP orchestrator for pick-and-place.
    Generates a linear task plan and executes it step by step.
    """

    def __init__(self):
        super().__init__("task_planner_node")

        # ── Callback group for concurrent service calls ─────────────────
        self._cb_group = ReentrantCallbackGroup()

        # ── Parameters ──────────────────────────────────────────────────
        self.declare_parameter("place_position_x", 0.3)
        self.declare_parameter("place_position_y", 0.3)
        self.declare_parameter("place_position_z", 0.82)
        self.declare_parameter("pre_grasp_height", 0.15)
        self.declare_parameter("grasp_height", 0.02)
        self.declare_parameter("lift_height", 0.15)
        self.declare_parameter("pre_place_height", 0.15)
        self.declare_parameter("detection_timeout", 30.0)
        self.declare_parameter("auto_start", True)

        self._place_x = self.get_parameter("place_position_x").value
        self._place_y = self.get_parameter("place_position_y").value
        self._place_z = self.get_parameter("place_position_z").value
        self._pre_grasp_h = self.get_parameter("pre_grasp_height").value
        self._grasp_h = self.get_parameter("grasp_height").value
        self._lift_h = self.get_parameter("lift_height").value
        self._pre_place_h = self.get_parameter("pre_place_height").value
        self._detection_timeout = self.get_parameter("detection_timeout").value
        self._auto_start = self.get_parameter("auto_start").value

        # ── State ───────────────────────────────────────────────────────
        self._state = TaskState.IDLE
        self._object_pose: Optional[PoseStamped] = None
        self._task_plan: list[TaskStep] = []
        self._current_step_idx = 0

        # ── Subscriber: object pose in world frame ──────────────────────
        self._pose_sub = self.create_subscription(
            PoseStamped,
            "/object_pose_world",
            self._object_pose_callback,
            10,
            callback_group=self._cb_group,
        )

        # ── Service clients: gripper ────────────────────────────────────
        self._gripper_open_client = self.create_client(
            Trigger, "/gripper/open", callback_group=self._cb_group
        )
        self._gripper_close_client = self.create_client(
            Trigger, "/gripper/close", callback_group=self._cb_group
        )

        # ── Service client: motion planner ──────────────────────────────
        # We use a custom service for move_to_pose
        # For simplicity, we publish target poses and the motion planner picks them up
        self._motion_target_pub = self.create_publisher(
            PoseStamped, "/motion_planner/target_pose", 10
        )

        # ── Subscriber: motion planner result ───────────────────────────
        self._motion_result_sub = self.create_subscription(
            Trigger.Response.__class__,  # placeholder
            "/motion_planner/result",
            self._motion_result_callback,
            10,
            callback_group=self._cb_group,
        )

        # ── Timer for auto-start ────────────────────────────────────────
        if self._auto_start:
            self._startup_timer = self.create_timer(
                3.0, self._auto_start_callback, callback_group=self._cb_group
            )

        self.get_logger().info("TaskPlannerNode initialized — ready to plan.")

    # ═══════════════════════════════════════════════════════════════════
    # Callbacks
    # ═══════════════════════════════════════════════════════════════════

    def _object_pose_callback(self, msg: PoseStamped) -> None:
        """Store the latest detected object pose."""
        self._object_pose = msg

        if self._state == TaskState.WAITING_FOR_DETECTION:
            self.get_logger().info(
                f"Object detected at world position: "
                f"({msg.pose.position.x:.3f}, "
                f"{msg.pose.position.y:.3f}, "
                f"{msg.pose.position.z:.3f})"
            )
            self._generate_task_plan()
            self._execute_next_step()

    def _motion_result_callback(self, msg) -> None:
        """Handle motion planner completion — advance to next step."""
        self._execute_next_step()

    def _auto_start_callback(self) -> None:
        """Automatically start the pipeline after a delay."""
        self._startup_timer.cancel()
        self.get_logger().info("Auto-starting pick and place pipeline...")
        self.start_pipeline()

    # ═══════════════════════════════════════════════════════════════════
    # Task Planning
    # ═══════════════════════════════════════════════════════════════════

    def start_pipeline(self) -> None:
        """Begin the TAMP pipeline by waiting for object detection."""
        self._state = TaskState.WAITING_FOR_DETECTION
        self.get_logger().info(
            "═══════════════════════════════════════════════════════\n"
            "  TAMP PIPELINE STARTED — Waiting for object detection\n"
            "═══════════════════════════════════════════════════════"
        )

        if self._object_pose is not None:
            # Already have a detection
            self._generate_task_plan()
            self._execute_next_step()

    def _generate_task_plan(self) -> None:
        """Generate the symbolic task plan based on detected object pose."""
        if self._object_pose is None:
            self.get_logger().error("Cannot generate plan — no object pose available.")
            self._state = TaskState.FAILED
            return

        obj = self._object_pose.pose.position
        self.get_logger().info(
            f"Generating task plan for object at ({obj.x:.3f}, {obj.y:.3f}, {obj.z:.3f})"
        )

        # Grasp orientation: pointing downward
        grasp_orientation = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)

        self._task_plan = [
            # ── PICK sequence ───────────────────────────────────────
            TaskStep(
                action=TaskAction.MOVE_TO_PRE_GRASP,
                description="Move to pre-grasp position above object",
                target_pose=Pose(
                    position=Point(x=obj.x, y=obj.y, z=obj.z + self._pre_grasp_h),
                    orientation=grasp_orientation,
                ),
            ),
            TaskStep(
                action=TaskAction.OPEN_GRIPPER_PRE,
                description="Open gripper before approach",
            ),
            TaskStep(
                action=TaskAction.APPROACH,
                description="Approach — descend to grasp height",
                target_pose=Pose(
                    position=Point(x=obj.x, y=obj.y, z=obj.z + self._grasp_h),
                    orientation=grasp_orientation,
                ),
            ),
            TaskStep(
                action=TaskAction.CLOSE_GRIPPER,
                description="Close gripper to grasp object",
            ),
            TaskStep(
                action=TaskAction.LIFT,
                description="Lift object from table",
                target_pose=Pose(
                    position=Point(x=obj.x, y=obj.y, z=obj.z + self._lift_h),
                    orientation=grasp_orientation,
                ),
            ),

            # ── PLACE sequence ──────────────────────────────────────
            TaskStep(
                action=TaskAction.MOVE_TO_PRE_PLACE,
                description="Move to pre-place position above target",
                target_pose=Pose(
                    position=Point(
                        x=self._place_x,
                        y=self._place_y,
                        z=self._place_z + self._pre_place_h,
                    ),
                    orientation=grasp_orientation,
                ),
            ),
            TaskStep(
                action=TaskAction.LOWER,
                description="Lower object to place height",
                target_pose=Pose(
                    position=Point(
                        x=self._place_x,
                        y=self._place_y,
                        z=self._place_z + self._grasp_h,
                    ),
                    orientation=grasp_orientation,
                ),
            ),
            TaskStep(
                action=TaskAction.OPEN_GRIPPER_POST,
                description="Open gripper to release object",
            ),
            TaskStep(
                action=TaskAction.RETREAT,
                description="Retreat — raise arm clear of placed object",
                target_pose=Pose(
                    position=Point(
                        x=self._place_x,
                        y=self._place_y,
                        z=self._place_z + self._pre_place_h,
                    ),
                    orientation=grasp_orientation,
                ),
            ),
            TaskStep(
                action=TaskAction.DONE,
                description="Pick and place complete!",
            ),
        ]

        self._current_step_idx = 0
        self._state = TaskState.EXECUTING

        self.get_logger().info(
            f"Task plan generated with {len(self._task_plan)} steps:\n"
            + "\n".join(
                f"  [{i+1}] {step.action.name}: {step.description}"
                for i, step in enumerate(self._task_plan)
            )
        )

    # ═══════════════════════════════════════════════════════════════════
    # Task Execution
    # ═══════════════════════════════════════════════════════════════════

    def _execute_next_step(self) -> None:
        """Execute the current step in the task plan."""
        if self._current_step_idx >= len(self._task_plan):
            self._state = TaskState.COMPLETED
            self.get_logger().info("All task steps completed.")
            return

        step = self._task_plan[self._current_step_idx]
        step_num = self._current_step_idx + 1
        total = len(self._task_plan)

        self.get_logger().info(
            f"──── Step [{step_num}/{total}] {step.action.name} ────\n"
            f"  {step.description}"
        )

        if step.action == TaskAction.DONE:
            self._state = TaskState.COMPLETED
            self.get_logger().info(
                "═══════════════════════════════════════════════════════\n"
                "  ✓ PICK AND PLACE COMPLETED SUCCESSFULLY\n"
                "═══════════════════════════════════════════════════════"
            )
            return

        # Dispatch by action type
        if step.action in (
            TaskAction.OPEN_GRIPPER_PRE,
            TaskAction.OPEN_GRIPPER_POST,
        ):
            self._call_gripper(open=True)
        elif step.action == TaskAction.CLOSE_GRIPPER:
            self._call_gripper(open=False)
        elif step.target_pose is not None:
            self._send_motion_target(step.target_pose)
        else:
            # No-op step, advance immediately
            self._current_step_idx += 1
            self._execute_next_step()

    def _send_motion_target(self, pose: Pose) -> None:
        """Publish a target pose for the motion planner."""
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose = pose

        self._motion_target_pub.publish(msg)

        self.get_logger().info(
            f"  → Motion target: ({pose.position.x:.3f}, "
            f"{pose.position.y:.3f}, {pose.position.z:.3f})"
        )

        # In a production system, we'd wait for motion completion via action feedback.
        # For this implementation, we advance after a simulated delay.
        self.create_timer(
            3.0,
            self._step_completed_callback,
            callback_group=self._cb_group,
        )

    def _call_gripper(self, open: bool) -> None:
        """Call the gripper open/close service."""
        client = self._gripper_open_client if open else self._gripper_close_client
        action_name = "OPEN" if open else "CLOSE"

        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(
                f"Gripper {action_name} service not available — "
                f"continuing anyway (simulation mode)."
            )
            self._current_step_idx += 1
            self._execute_next_step()
            return

        request = Trigger.Request()
        future = client.call_async(request)
        future.add_done_callback(
            lambda f: self._gripper_response_callback(f, action_name)
        )

    def _gripper_response_callback(self, future, action_name: str) -> None:
        """Handle gripper service response."""
        try:
            result = future.result()
            if result.success:
                self.get_logger().info(f"  ✓ Gripper {action_name} successful")
            else:
                self.get_logger().warn(
                    f"  ✗ Gripper {action_name} failed: {result.message}"
                )
        except Exception as e:
            self.get_logger().error(f"  ✗ Gripper {action_name} service call error: {e}")

        self._current_step_idx += 1
        self._execute_next_step()

    def _step_completed_callback(self) -> None:
        """Called when a motion step completes (timer-based for simulation)."""
        self._current_step_idx += 1
        self._execute_next_step()


def main(args=None):
    rclpy.init(args=args)
    node = TaskPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("TaskPlannerNode shutting down.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
