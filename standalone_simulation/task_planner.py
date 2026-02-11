"""
task_planner.py
───────────────
Purpose:
  Symbolic Task and Motion Planning (TAMP) engine.
  Equivalent to the ROS 2 task_planner_node.py.

  Generates and executes the symbolic plan:
    DETECT → PRE_GRASP → OPEN → APPROACH → GRASP → LIFT →
    PRE_PLACE → LOWER → RELEASE → RETREAT → DONE

  Each step is dispatched to the appropriate controller
  (motion planner or gripper).
"""

import numpy as np
import time
from enum import Enum, auto
from dataclasses import dataclass
from typing import Optional, List, Callable
from config import Config


# ═══════════════════════════════════════════════════════════════════════
# Task Plan Data Structures
# ═══════════════════════════════════════════════════════════════════════

class Action(Enum):
    """Symbolic actions in the TAMP pipeline."""
    DETECT = auto()
    MOVE_TO_PRE_GRASP = auto()
    OPEN_GRIPPER = auto()
    APPROACH = auto()
    CLOSE_GRIPPER = auto()
    LIFT = auto()
    MOVE_TO_PRE_PLACE = auto()
    LOWER = auto()
    RELEASE_GRIPPER = auto()
    RETREAT = auto()
    DONE = auto()


class StepType(Enum):
    """Type of primitive to execute."""
    MOTION = auto()
    GRIPPER_OPEN = auto()
    GRIPPER_CLOSE = auto()
    TERMINAL = auto()


@dataclass
class TaskStep:
    """A single step in the task plan."""
    action: Action
    step_type: StepType
    description: str
    target_position: Optional[np.ndarray] = None
    target_orientation: Optional[np.ndarray] = None


class PlanStatus(Enum):
    """Task plan execution status."""
    NOT_STARTED = auto()
    EXECUTING = auto()
    COMPLETED = auto()
    FAILED = auto()


# ═══════════════════════════════════════════════════════════════════════
# Task Planner
# ═══════════════════════════════════════════════════════════════════════

class TaskPlanner:
    """
    Symbolic TAMP planner for pick-and-place.
    Generates a linear plan and provides step-by-step execution.
    """

    def __init__(self, config: Config = None):
        self.cfg = config or Config()
        self._plan: List[TaskStep] = []
        self._current_step: int = 0
        self._status: PlanStatus = PlanStatus.NOT_STARTED

    @property
    def status(self) -> PlanStatus:
        return self._status

    @property
    def current_step(self) -> Optional[TaskStep]:
        if 0 <= self._current_step < len(self._plan):
            return self._plan[self._current_step]
        return None

    @property
    def progress(self) -> str:
        if not self._plan:
            return "No plan"
        return f"Step {self._current_step + 1}/{len(self._plan)}"

    @property
    def plan(self) -> List[TaskStep]:
        return self._plan

    # ═══════════════════════════════════════════════════════════════
    # Plan Generation
    # ═══════════════════════════════════════════════════════════════

    def generate_plan(self, object_position: np.ndarray) -> List[TaskStep]:
        """
        Generate a symbolic pick-and-place plan given the detected object pose.

        This implements the TAMP decomposition:
          Task: pick(obj) → move(target) → place(obj)
          Motion: each high-level action → specific 6-DOF target

        Args:
            object_position: 3D position of detected object in world frame

        Returns:
            List of TaskSteps forming the complete plan
        """
        obj = object_position
        place = np.array(self.cfg.task.place_position)

        # Downward-pointing orientation
        down_orn = np.array([np.pi, 0, 0])  # Euler: pointing down

        print("\n" + "═" * 60)
        print("  TASK PLANNER — Generating Symbolic Plan")
        print("═" * 60)
        print(f"  Object position: ({obj[0]:.3f}, {obj[1]:.3f}, {obj[2]:.3f})")
        print(f"  Place target:    ({place[0]:.3f}, {place[1]:.3f}, {place[2]:.3f})")
        print()

        self._plan = [
            # ── PICK SEQUENCE ───────────────────────────────────
            TaskStep(
                action=Action.MOVE_TO_PRE_GRASP,
                step_type=StepType.MOTION,
                description="Move to pre-grasp position (above object)",
                target_position=np.array([
                    obj[0], obj[1], obj[2] + self.cfg.task.pre_grasp_height
                ]),
                target_orientation=down_orn,
            ),
            TaskStep(
                action=Action.OPEN_GRIPPER,
                step_type=StepType.GRIPPER_OPEN,
                description="Open gripper before approach",
            ),
            TaskStep(
                action=Action.APPROACH,
                step_type=StepType.MOTION,
                description="Approach — descend to grasp height",
                target_position=np.array([
                    obj[0], obj[1], obj[2] + self.cfg.task.grasp_height
                ]),
                target_orientation=down_orn,
            ),
            TaskStep(
                action=Action.CLOSE_GRIPPER,
                step_type=StepType.GRIPPER_CLOSE,
                description="Close gripper — grasp object",
            ),
            TaskStep(
                action=Action.LIFT,
                step_type=StepType.MOTION,
                description="Lift object from table",
                target_position=np.array([
                    obj[0], obj[1], obj[2] + self.cfg.task.lift_height
                ]),
                target_orientation=down_orn,
            ),

            # ── PLACE SEQUENCE ──────────────────────────────────
            TaskStep(
                action=Action.MOVE_TO_PRE_PLACE,
                step_type=StepType.MOTION,
                description="Move to pre-place position (above target)",
                target_position=np.array([
                    place[0], place[1], place[2] + self.cfg.task.pre_place_height
                ]),
                target_orientation=down_orn,
            ),
            TaskStep(
                action=Action.LOWER,
                step_type=StepType.MOTION,
                description="Lower object to place height",
                target_position=np.array([
                    place[0], place[1], place[2] + self.cfg.task.grasp_height
                ]),
                target_orientation=down_orn,
            ),
            TaskStep(
                action=Action.RELEASE_GRIPPER,
                step_type=StepType.GRIPPER_OPEN,
                description="Open gripper — release object",
            ),
            TaskStep(
                action=Action.RETREAT,
                step_type=StepType.MOTION,
                description="Retreat — raise arm clear",
                target_position=np.array([
                    place[0], place[1], place[2] + self.cfg.task.pre_place_height
                ]),
                target_orientation=down_orn,
            ),
            TaskStep(
                action=Action.DONE,
                step_type=StepType.TERMINAL,
                description="Pick and place complete!",
            ),
        ]

        self._current_step = 0
        self._status = PlanStatus.EXECUTING

        # Print plan
        print("  Generated plan:")
        for i, step in enumerate(self._plan):
            pos_str = ""
            if step.target_position is not None:
                p = step.target_position
                pos_str = f" → ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})"
            print(f"    [{i+1:2d}] {step.action.name:<22s} {step.description}{pos_str}")

        print("═" * 60 + "\n")
        return self._plan

    # ═══════════════════════════════════════════════════════════════
    # Plan Execution
    # ═══════════════════════════════════════════════════════════════

    def get_next_step(self) -> Optional[TaskStep]:
        """Get the next step to execute without advancing."""
        if self._current_step < len(self._plan):
            return self._plan[self._current_step]
        return None

    def advance(self, success: bool = True) -> Optional[TaskStep]:
        """
        Mark current step as done and advance to next.

        Args:
            success: Whether the current step succeeded

        Returns:
            The next step, or None if plan is complete/failed
        """
        if not success:
            step = self._plan[self._current_step] if self._current_step < len(self._plan) else None
            self._status = PlanStatus.FAILED
            print(f"  [✗] Step FAILED: {step.description if step else 'unknown'}")
            return None

        self._current_step += 1

        if self._current_step >= len(self._plan):
            self._status = PlanStatus.COMPLETED
            return None

        return self._plan[self._current_step]

    def reset(self) -> None:
        """Reset the planner to initial state."""
        self._plan = []
        self._current_step = 0
        self._status = PlanStatus.NOT_STARTED
