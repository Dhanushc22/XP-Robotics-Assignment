"""
config.py
─────────
Purpose:
  Centralized configuration for the standalone pick-and-place simulation.
  All tunable parameters — equivalent to the ROS 2 YAML parameter files.
"""

import numpy as np
from dataclasses import dataclass
from typing import Tuple


@dataclass
class RobotConfig:
    """xArm7 robot configuration."""
    base_position: np.ndarray = None
    num_joints: int = 7

    # DH-like link lengths (simplified xArm7)
    link_lengths: Tuple[float, ...] = (0.15, 0.267, 0.293, 0.0525, 0.2775, 0.0525, 0.076, 0.076)

    # Joint limits (radians)
    joint_lower: Tuple[float, ...] = (-6.28, -2.06, -6.28, -0.19, -6.28, -1.69, -6.28)
    joint_upper: Tuple[float, ...] = (6.28, 2.09, 6.28, 3.93, 6.28, 3.14, 6.28)

    # Named configs
    home_config: Tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    ready_config: Tuple[float, ...] = (0.0, -0.5, 0.0, 1.0, 0.0, 0.5, 0.0)

    velocity_scaling: float = 0.3

    def __post_init__(self):
        if self.base_position is None:
            self.base_position = np.array([0.0, 0.0, 0.0])


@dataclass
class GripperConfig:
    """Parallel gripper settings."""
    open_width: float = 0.04
    close_width: float = 0.005
    finger_length: float = 0.05


@dataclass
class CameraConfig:
    """Eye-in-hand camera settings."""
    image_width: int = 640
    image_height: int = 480
    fov: float = 60.0

    @property
    def fx(self) -> float:
        return self.image_width / (2.0 * np.tan(np.radians(self.fov / 2.0)))

    @property
    def fy(self) -> float:
        return self.fx

    @property
    def cx(self) -> float:
        return self.image_width / 2.0

    @property
    def cy(self) -> float:
        return self.image_height / 2.0


@dataclass
class PerceptionConfig:
    """Object detection settings."""
    hsv_lower_1: Tuple[int, int, int] = (0, 120, 70)
    hsv_upper_1: Tuple[int, int, int] = (10, 255, 255)
    hsv_lower_2: Tuple[int, int, int] = (170, 120, 70)
    hsv_upper_2: Tuple[int, int, int] = (180, 255, 255)
    min_contour_area: int = 100
    object_real_size: float = 0.04


@dataclass
class TaskConfig:
    """Task planning parameters."""
    object_position: Tuple[float, float, float] = (0.4, 0.0, 0.82)
    place_position: Tuple[float, float, float] = (0.3, 0.3, 0.82)
    table_height: float = 0.78
    pre_grasp_height: float = 0.15
    grasp_height: float = 0.02
    lift_height: float = 0.20
    pre_place_height: float = 0.15


@dataclass
class WorldConfig:
    """Simulation world setup."""
    table_center: Tuple[float, float, float] = (0.5, 0.0, 0.0)
    table_size: Tuple[float, float, float] = (0.8, 1.2, 0.78)

    cube_position: Tuple[float, float, float] = (0.4, 0.0, 0.82)
    cube_size: float = 0.04
    cube_color: str = "red"

    target_position: Tuple[float, float, float] = (0.3, 0.3, 0.80)
    target_color: str = "lime"


class Config:
    """Global configuration container."""
    robot = RobotConfig()
    gripper = GripperConfig()
    camera = CameraConfig()
    perception = PerceptionConfig()
    task = TaskConfig()
    world = WorldConfig()
