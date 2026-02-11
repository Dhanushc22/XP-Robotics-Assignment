"""
simulation_world.py
───────────────────
Purpose:
  3D visualization of the pick-and-place simulation using Matplotlib.
  No PyBullet or Gazebo needed — pure Python + Matplotlib.

  Renders:
    - Table surface
    - Red cube (movable)
    - Green target marker
    - 7-DOF robot arm with joints and links
    - Gripper fingers
    - Motion trails
    - Status text overlay
"""

import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from typing import List, Tuple, Optional
from config import Config
from robot_model import RobotArm


class SimulationWorld:
    """
    Matplotlib-based 3D simulation environment.
    Equivalent to Gazebo — provides visualization and world state.
    """

    def __init__(self, config: Config = None):
        self.cfg = config or Config()
        self.robot = RobotArm(self.cfg)

        # World state
        self._cube_position = np.array(self.cfg.world.cube_position, dtype=float)
        self._cube_grasped = False

        # Visualization
        self._fig = None
        self._ax = None
        self._trail_positions: List[np.ndarray] = []
        self._step_count = 0

        self._init_visualization()
        print("[✓] Simulation world initialized (Matplotlib 3D)")

    # ═══════════════════════════════════════════════════════════════
    # Visualization Setup
    # ═══════════════════════════════════════════════════════════════

    def _init_visualization(self) -> None:
        """Set up the Matplotlib 3D figure."""
        plt.ion()  # Interactive mode
        self._fig = plt.figure(figsize=(12, 9))
        self._fig.patch.set_facecolor('#1a1a2e')
        self._ax = self._fig.add_subplot(111, projection='3d')

        self._fig.canvas.manager.set_window_title(
            'Vision-Based Pick & Place — TAMP Simulation'
        )

        self._setup_axes()
        self.render("Initializing...")
        plt.pause(0.5)

    def _setup_axes(self) -> None:
        """Configure 3D axes appearance."""
        ax = self._ax
        ax.set_facecolor('#16213e')

        ax.set_xlim([-0.3, 0.8])
        ax.set_ylim([-0.5, 0.6])
        ax.set_zlim([0.0, 1.2])

        ax.set_xlabel('X (m)', color='white', fontsize=10, labelpad=10)
        ax.set_ylabel('Y (m)', color='white', fontsize=10, labelpad=10)
        ax.set_zlabel('Z (m)', color='white', fontsize=10, labelpad=10)

        ax.tick_params(colors='white', labelsize=7)
        ax.xaxis.pane.fill = False
        ax.yaxis.pane.fill = False
        ax.zaxis.pane.fill = False

        ax.view_init(elev=25, azim=-55)

    # ═══════════════════════════════════════════════════════════════
    # Rendering
    # ═══════════════════════════════════════════════════════════════

    def render(self, status_text: str = "", step_info: str = "") -> None:
        """Render the full scene."""
        self._ax.cla()
        self._setup_axes()

        self._draw_ground()
        self._draw_table()
        self._draw_target_marker()
        self._draw_cube()
        self._draw_robot()
        self._draw_trail()
        self._draw_status(status_text, step_info)

        self._fig.canvas.draw_idle()
        self._fig.canvas.flush_events()
        plt.pause(0.05)

    def _draw_ground(self) -> None:
        """Draw ground plane."""
        xx, yy = np.meshgrid(
            np.linspace(-0.5, 1.0, 2),
            np.linspace(-0.8, 0.8, 2),
        )
        zz = np.zeros_like(xx)
        self._ax.plot_surface(xx, yy, zz, alpha=0.15, color='#4a4e69')

    def _draw_table(self) -> None:
        """Draw the table as a 3D box."""
        cx, cy, _ = self.cfg.world.table_center
        w, d, h = self.cfg.world.table_size
        hw, hd = w / 2, d / 2

        # Table top
        vertices = [
            [cx - hw, cy - hd, h],
            [cx + hw, cy - hd, h],
            [cx + hw, cy + hd, h],
            [cx - hw, cy + hd, h],
        ]
        face = Poly3DCollection([vertices], alpha=0.6, facecolor='#8B6914', edgecolor='#5C4A0A', linewidth=0.5)
        self._ax.add_collection3d(face)

        # Table legs
        leg_positions = [
            (cx - hw + 0.05, cy - hd + 0.05),
            (cx + hw - 0.05, cy - hd + 0.05),
            (cx - hw + 0.05, cy + hd - 0.05),
            (cx + hw - 0.05, cy + hd - 0.05),
        ]
        for lx, ly in leg_positions:
            self._ax.plot([lx, lx], [ly, ly], [0, h], color='#6B4226', linewidth=2, alpha=0.7)

    def _draw_cube(self) -> None:
        """Draw the red cube at its current position."""
        pos = self._cube_position
        s = self.cfg.world.cube_size / 2.0

        # 6 faces of the cube
        faces = [
            [[pos[0]-s, pos[1]-s, pos[2]-s], [pos[0]+s, pos[1]-s, pos[2]-s],
             [pos[0]+s, pos[1]+s, pos[2]-s], [pos[0]-s, pos[1]+s, pos[2]-s]],
            [[pos[0]-s, pos[1]-s, pos[2]+s], [pos[0]+s, pos[1]-s, pos[2]+s],
             [pos[0]+s, pos[1]+s, pos[2]+s], [pos[0]-s, pos[1]+s, pos[2]+s]],
            [[pos[0]-s, pos[1]-s, pos[2]-s], [pos[0]+s, pos[1]-s, pos[2]-s],
             [pos[0]+s, pos[1]-s, pos[2]+s], [pos[0]-s, pos[1]-s, pos[2]+s]],
            [[pos[0]-s, pos[1]+s, pos[2]-s], [pos[0]+s, pos[1]+s, pos[2]-s],
             [pos[0]+s, pos[1]+s, pos[2]+s], [pos[0]-s, pos[1]+s, pos[2]+s]],
            [[pos[0]-s, pos[1]-s, pos[2]-s], [pos[0]-s, pos[1]+s, pos[2]-s],
             [pos[0]-s, pos[1]+s, pos[2]+s], [pos[0]-s, pos[1]-s, pos[2]+s]],
            [[pos[0]+s, pos[1]-s, pos[2]-s], [pos[0]+s, pos[1]+s, pos[2]-s],
             [pos[0]+s, pos[1]+s, pos[2]+s], [pos[0]+s, pos[1]-s, pos[2]+s]],
        ]

        cube_collection = Poly3DCollection(
            faces, alpha=0.85, facecolor='#FF2020',
            edgecolor='#AA0000', linewidth=0.5,
        )
        self._ax.add_collection3d(cube_collection)

        # Label
        self._ax.text(
            pos[0], pos[1], pos[2] + s + 0.02,
            "CUBE", color='#FF6666', fontsize=7, ha='center', fontweight='bold',
        )

    def _draw_target_marker(self) -> None:
        """Draw the green place-target marker."""
        pos = self.cfg.world.target_position
        s = self.cfg.world.cube_size * 0.75

        vertices = [
            [pos[0] - s, pos[1] - s, pos[2]],
            [pos[0] + s, pos[1] - s, pos[2]],
            [pos[0] + s, pos[1] + s, pos[2]],
            [pos[0] - s, pos[1] + s, pos[2]],
        ]
        marker = Poly3DCollection(
            [vertices], alpha=0.5, facecolor='#00FF88',
            edgecolor='#00AA55', linewidth=1,
        )
        self._ax.add_collection3d(marker)

        self._ax.text(
            pos[0], pos[1], pos[2] + 0.03,
            "TARGET", color='#00FF88', fontsize=7, ha='center', fontweight='bold',
        )

    def _draw_robot(self) -> None:
        """Draw the 7-DOF robot arm with joints and links."""
        positions = self.robot.forward_kinematics()

        # Draw links (thick lines)
        xs = [p[0] for p in positions]
        ys = [p[1] for p in positions]
        zs = [p[2] for p in positions]

        # Gradient color for links
        colors = ['#4FC3F7', '#29B6F6', '#03A9F4', '#039BE5',
                  '#0288D1', '#0277BD', '#01579B', '#014C8A', '#013B6F']

        for i in range(len(positions) - 1):
            color = colors[min(i, len(colors) - 1)]
            lw = 5 - i * 0.4
            self._ax.plot(
                [xs[i], xs[i+1]], [ys[i], ys[i+1]], [zs[i], zs[i+1]],
                color=color, linewidth=max(lw, 2), solid_capstyle='round',
            )

        # Draw joints (spheres)
        for i, pos in enumerate(positions):
            size = 40 - i * 3
            color = '#FFC107' if i < len(positions) - 1 else '#FF5722'
            self._ax.scatter(
                pos[0], pos[1], pos[2],
                s=max(size, 15), c=color, alpha=0.9,
                edgecolors='white', linewidths=0.5, zorder=5,
            )

        # Draw gripper
        self._draw_gripper(positions[-1])

        # Store trail
        self._trail_positions.append(positions[-1].copy())
        if len(self._trail_positions) > 100:
            self._trail_positions = self._trail_positions[-100:]

    def _draw_gripper(self, ee_pos: np.ndarray) -> None:
        """Draw the parallel gripper at end-effector position."""
        left, right = self.robot.get_gripper_tips()

        # Gripper fingers
        finger_color = '#66BB6A' if self.robot.gripper_open else '#EF5350'
        self._ax.plot(
            [ee_pos[0], left[0]], [ee_pos[1], left[1]], [ee_pos[2], left[2]],
            color=finger_color, linewidth=3, solid_capstyle='round',
        )
        self._ax.plot(
            [ee_pos[0], right[0]], [ee_pos[1], right[1]], [ee_pos[2], right[2]],
            color=finger_color, linewidth=3, solid_capstyle='round',
        )

        # Finger tips
        self._ax.scatter(
            [left[0], right[0]], [left[1], right[1]], [left[2], right[2]],
            s=20, c=finger_color, alpha=0.9,
        )

        # Gripper state label
        state = "OPEN" if self.robot.gripper_open else "CLOSED"
        self._ax.text(
            ee_pos[0], ee_pos[1], ee_pos[2] + 0.04,
            f"⬡ {state}", color=finger_color, fontsize=7,
            ha='center', fontweight='bold',
        )

    def _draw_trail(self) -> None:
        """Draw the EE motion trail."""
        if len(self._trail_positions) > 1:
            trail = np.array(self._trail_positions)
            self._ax.plot(
                trail[:, 0], trail[:, 1], trail[:, 2],
                color='#FFD700', linewidth=0.8, alpha=0.4,
                linestyle='--',
            )

    def _draw_status(self, status: str, step_info: str) -> None:
        """Draw status text overlay."""
        title = f"Pick & Place TAMP Simulation"
        if step_info:
            title += f"  |  {step_info}"

        self._ax.set_title(title, color='white', fontsize=12, fontweight='bold', pad=15)

        if status:
            self._ax.text2D(
                0.02, 0.95, status,
                transform=self._ax.transAxes,
                color='#00E676', fontsize=10,
                fontweight='bold',
                bbox=dict(boxstyle='round,pad=0.3', facecolor='#1a1a2e', alpha=0.8, edgecolor='#00E676'),
            )

    # ═══════════════════════════════════════════════════════════════
    # World State
    # ═══════════════════════════════════════════════════════════════

    def get_cube_position(self) -> np.ndarray:
        """Get current cube position (ground truth)."""
        return self._cube_position.copy()

    def set_cube_position(self, pos: np.ndarray) -> None:
        """Set cube position (used during grasping/placing)."""
        self._cube_position = pos.copy()

    def update_cube_if_grasped(self) -> None:
        """If cube is grasped, move it with the EE."""
        if self._cube_grasped:
            ee_pos = self.robot.get_ee_position()
            self._cube_position = ee_pos.copy()
            self._cube_position[2] -= 0.03  # Offset below EE

    def grasp_cube(self) -> bool:
        """Attempt to grasp the cube."""
        ee_pos = self.robot.get_ee_position()
        distance = np.linalg.norm(ee_pos - self._cube_position)

        if distance < 0.1:
            self._cube_grasped = True
            self.robot.attach_object("red_cube")
            return True
        return False

    def release_cube(self) -> None:
        """Release the cube at current position."""
        self._cube_grasped = False
        self.robot.detach_object()
        # Cube drops to table height
        self._cube_position[2] = self.cfg.world.table_size[2] + self.cfg.world.cube_size / 2.0

    def generate_camera_image(self) -> np.ndarray:
        """
        Generate a synthetic camera image of the scene.
        Creates a rendered view showing the red cube for OpenCV detection.
        """
        width = self.cfg.camera.image_width
        height = self.cfg.camera.image_height

        # Create a synthetic image with the red cube
        image = np.zeros((height, width, 3), dtype=np.uint8)

        # Background: dark gray table surface
        image[:, :] = [60, 50, 40]  # BGR dark brown

        # Draw the red cube in the image
        ee_pos = self.robot.get_ee_position()
        cube_pos = self._cube_position

        # Simple projection: map cube XY relative to camera to pixel coords
        dx = cube_pos[0] - ee_pos[0]
        dy = cube_pos[1] - ee_pos[1]
        dz = max(ee_pos[2] - cube_pos[2], 0.1)

        # Pinhole projection
        u = int(width / 2 + (dy * self.cfg.camera.fx / dz))
        v = int(height / 2 + (dx * self.cfg.camera.fx / dz))

        # Apparent size
        apparent_size = int(self.cfg.perception.object_real_size * self.cfg.camera.fx / dz)
        apparent_size = max(apparent_size, 5)

        # Draw red cube rectangle
        x1 = max(0, u - apparent_size // 2)
        y1 = max(0, v - apparent_size // 2)
        x2 = min(width, u + apparent_size // 2)
        y2 = min(height, v + apparent_size // 2)

        if 0 <= u < width and 0 <= v < height:
            image[y1:y2, x1:x2] = [0, 0, 220]  # BGR red

        # Add some noise for realism
        noise = np.random.normal(0, 5, image.shape).astype(np.int16)
        image = np.clip(image.astype(np.int16) + noise, 0, 255).astype(np.uint8)

        return image

    def close(self) -> None:
        """Close the visualization."""
        plt.close('all')
