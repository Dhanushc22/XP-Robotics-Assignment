"""
robot_model.py
──────────────
Purpose:
  Simplified 7-DOF robot arm kinematics + gripper model.
  Uses forward kinematics to compute joint positions for 3D visualization.
  Uses analytical IK for motion planning.

  Equivalent to: MoveIt 2 + robot_state_publisher + gripper_controller
  No external physics engine needed — pure NumPy math.
"""

import numpy as np
from typing import List, Tuple, Optional
from config import Config


def rotation_z(theta: float) -> np.ndarray:
    """Rotation matrix around Z axis."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [c, -s, 0, 0],
        [s,  c, 0, 0],
        [0,  0, 1, 0],
        [0,  0, 0, 1],
    ])


def rotation_y(theta: float) -> np.ndarray:
    """Rotation matrix around Y axis."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [ c, 0, s, 0],
        [ 0, 1, 0, 0],
        [-s, 0, c, 0],
        [ 0, 0, 0, 1],
    ])


def translation(x: float, y: float, z: float) -> np.ndarray:
    """Translation matrix."""
    return np.array([
        [1, 0, 0, x],
        [0, 1, 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1],
    ])


class RobotArm:
    """
    7-DOF robot arm model with forward/inverse kinematics.
    Provides joint positions for 3D rendering and IK for motion planning.
    """

    def __init__(self, config: Config = None):
        self.cfg = config or Config()

        # Link lengths (base→j1, j1→j2, j2→j3, ..., j7→EE)
        self._link_lengths = [0.15, 0.267, 0.293, 0.0525, 0.2775, 0.0525, 0.076, 0.076]

        # Joint state
        self._joint_angles = np.array(self.cfg.robot.ready_config, dtype=float)

        # Gripper state
        self._gripper_width = self.cfg.gripper.open_width
        self._gripper_open = True

        # Object attached
        self._attached_object = None

    @property
    def joint_angles(self) -> np.ndarray:
        return self._joint_angles.copy()

    @property
    def gripper_open(self) -> bool:
        return self._gripper_open

    @property
    def gripper_width(self) -> float:
        return self._gripper_width

    # ═══════════════════════════════════════════════════════════════
    # Forward Kinematics
    # ═══════════════════════════════════════════════════════════════

    def forward_kinematics(self, joint_angles: np.ndarray = None) -> List[np.ndarray]:
        """
        Compute the 3D position of each joint + end-effector.

        Returns:
            List of 3D positions [base, j1, j2, ..., j7, EE]
        """
        if joint_angles is None:
            joint_angles = self._joint_angles

        positions = []
        T = translation(*self.cfg.robot.base_position)
        positions.append(T[:3, 3].copy())

        # Base to joint 1: translate up, rotate Z
        T = T @ translation(0, 0, self._link_lengths[0])
        T = T @ rotation_z(joint_angles[0])
        positions.append(T[:3, 3].copy())

        # Joint 1 to 2: translate up, rotate Y
        T = T @ translation(0, 0, self._link_lengths[1])
        T = T @ rotation_y(joint_angles[1])
        positions.append(T[:3, 3].copy())

        # Joint 2 to 3: translate up, rotate Z
        T = T @ translation(0, 0, self._link_lengths[2])
        T = T @ rotation_z(joint_angles[2])
        positions.append(T[:3, 3].copy())

        # Joint 3 to 4: translate up, rotate Y
        T = T @ translation(0, 0, self._link_lengths[3])
        T = T @ rotation_y(joint_angles[3])
        positions.append(T[:3, 3].copy())

        # Joint 4 to 5: translate up, rotate Z
        T = T @ translation(0, 0, self._link_lengths[4])
        T = T @ rotation_z(joint_angles[4])
        positions.append(T[:3, 3].copy())

        # Joint 5 to 6: translate up, rotate Y
        T = T @ translation(0, 0, self._link_lengths[5])
        T = T @ rotation_y(joint_angles[5])
        positions.append(T[:3, 3].copy())

        # Joint 6 to 7: translate up, rotate Z
        T = T @ translation(0, 0, self._link_lengths[6])
        T = T @ rotation_z(joint_angles[6])
        positions.append(T[:3, 3].copy())

        # Joint 7 to EE
        T = T @ translation(0, 0, self._link_lengths[7])
        positions.append(T[:3, 3].copy())

        return positions

    def get_ee_position(self, joint_angles: np.ndarray = None) -> np.ndarray:
        """Get the end-effector position."""
        positions = self.forward_kinematics(joint_angles)
        return positions[-1]

    def get_ee_transform(self, joint_angles: np.ndarray = None) -> np.ndarray:
        """Get the full 4x4 transform of the end-effector."""
        if joint_angles is None:
            joint_angles = self._joint_angles

        T = translation(*self.cfg.robot.base_position)
        T = T @ translation(0, 0, self._link_lengths[0]) @ rotation_z(joint_angles[0])
        T = T @ translation(0, 0, self._link_lengths[1]) @ rotation_y(joint_angles[1])
        T = T @ translation(0, 0, self._link_lengths[2]) @ rotation_z(joint_angles[2])
        T = T @ translation(0, 0, self._link_lengths[3]) @ rotation_y(joint_angles[3])
        T = T @ translation(0, 0, self._link_lengths[4]) @ rotation_z(joint_angles[4])
        T = T @ translation(0, 0, self._link_lengths[5]) @ rotation_y(joint_angles[5])
        T = T @ translation(0, 0, self._link_lengths[6]) @ rotation_z(joint_angles[6])
        T = T @ translation(0, 0, self._link_lengths[7])
        return T

    # ═══════════════════════════════════════════════════════════════
    # Inverse Kinematics (Numerical — Jacobian-based)
    # ═══════════════════════════════════════════════════════════════

    def inverse_kinematics(
        self,
        target_pos: np.ndarray,
        max_iter: int = 200,
        tolerance: float = 0.005,
    ) -> Optional[np.ndarray]:
        """
        Compute joint angles to reach target position using
        damped least-squares (Levenberg-Marquardt) IK.

        Equivalent to MoveIt 2 IK solver.
        """
        q = self._joint_angles.copy()
        damping = 0.1

        for iteration in range(max_iter):
            current_pos = self.get_ee_position(q)
            error = target_pos - current_pos

            if np.linalg.norm(error) < tolerance:
                return q

            # Numerical Jacobian
            J = self._compute_jacobian(q)

            # Damped least-squares
            JT = J.T
            delta_q = JT @ np.linalg.solve(J @ JT + damping**2 * np.eye(3), error)

            q += delta_q

            # Clamp to joint limits
            for i in range(len(q)):
                q[i] = np.clip(
                    q[i],
                    self.cfg.robot.joint_lower[i],
                    self.cfg.robot.joint_upper[i],
                )

        # Return best effort
        final_error = np.linalg.norm(target_pos - self.get_ee_position(q))
        if final_error < tolerance * 10:
            return q
        return None

    def _compute_jacobian(self, q: np.ndarray, delta: float = 1e-6) -> np.ndarray:
        """Compute the 3×7 positional Jacobian numerically."""
        J = np.zeros((3, 7))
        pos0 = self.get_ee_position(q)

        for i in range(7):
            q_pert = q.copy()
            q_pert[i] += delta
            pos_pert = self.get_ee_position(q_pert)
            J[:, i] = (pos_pert - pos0) / delta

        return J

    # ═══════════════════════════════════════════════════════════════
    # Motion Control
    # ═══════════════════════════════════════════════════════════════

    def move_to_position(self, target_pos: np.ndarray) -> bool:
        """
        Plan and execute motion to target position.
        Returns True if IK solution found and applied.
        """
        solution = self.inverse_kinematics(target_pos)
        if solution is not None:
            self._joint_angles = solution
            return True
        return False

    def move_to_joints(self, joint_angles: np.ndarray) -> None:
        """Directly set joint angles."""
        self._joint_angles = joint_angles.copy()

    # ═══════════════════════════════════════════════════════════════
    # Gripper Control
    # ═══════════════════════════════════════════════════════════════

    def open_gripper(self) -> None:
        """Open the parallel gripper."""
        self._gripper_width = self.cfg.gripper.open_width
        self._gripper_open = True

    def close_gripper(self) -> None:
        """Close the parallel gripper."""
        self._gripper_width = self.cfg.gripper.close_width
        self._gripper_open = False

    def attach_object(self, obj_id: str) -> None:
        """Simulate grasping an object."""
        self._attached_object = obj_id

    def detach_object(self) -> Optional[str]:
        """Simulate releasing an object. Returns the detached object ID."""
        obj = self._attached_object
        self._attached_object = None
        return obj

    @property
    def attached_object(self) -> Optional[str]:
        return self._attached_object

    def get_gripper_tips(self) -> Tuple[np.ndarray, np.ndarray]:
        """Get the 3D positions of left and right finger tips."""
        ee_pos = self.get_ee_position()
        T = self.get_ee_transform()

        # Finger tips offset from EE
        half_w = self._gripper_width / 2.0
        finger_len = self.cfg.gripper.finger_length

        # Local frame offsets
        left_local = np.array([0, half_w, finger_len, 1])
        right_local = np.array([0, -half_w, finger_len, 1])

        left_world = (T @ left_local)[:3]
        right_world = (T @ right_local)[:3]

        return left_world, right_world
