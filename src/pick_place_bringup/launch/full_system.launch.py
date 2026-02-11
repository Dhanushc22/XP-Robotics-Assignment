"""
full_system.launch.py
─────────────────────
Purpose:
  Master launch file that brings up the complete pick-and-place pipeline:

    1. Simulation Layer   — Gazebo world + xArm7 + controllers
    2. Perception Layer   — Camera, object detection, TF broadcasting
    3. Planning Layer     — Task planner, MoveIt motion planner, gripper

  Each layer is included as a separate launch file for modularity.
  This file orchestrates them with proper timing and shared parameters.

Usage:
  ros2 launch pick_place_bringup full_system.launch.py
  ros2 launch pick_place_bringup full_system.launch.py use_sim_time:=true
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ══════════════════════════════════════════════════════════════════
    # Arguments
    # ══════════════════════════════════════════════════════════════════
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")

    declare_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use Gazebo simulation clock",
    )

    # ══════════════════════════════════════════════════════════════════
    # Package paths
    # ══════════════════════════════════════════════════════════════════
    gazebo_pkg = FindPackageShare("pick_place_gazebo")
    perception_pkg = FindPackageShare("pick_place_perception")
    planning_pkg = FindPackageShare("pick_place_planning")

    # ══════════════════════════════════════════════════════════════════
    # Layer 1: Simulation (Gazebo + Robot + Controllers)
    # ══════════════════════════════════════════════════════════════════
    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([gazebo_pkg, "launch", "simulation.launch.py"])
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # ══════════════════════════════════════════════════════════════════
    # Layer 2: Perception (delayed to allow sim startup)
    # ══════════════════════════════════════════════════════════════════
    perception_launch = TimerAction(
        period=8.0,  # Wait for Gazebo + robot to spawn
        actions=[
            LogInfo(msg="Starting perception layer..."),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        perception_pkg, "launch", "perception.launch.py"
                    ])
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                }.items(),
            ),
        ],
    )

    # ══════════════════════════════════════════════════════════════════
    # Layer 3: Planning (delayed to allow perception startup)
    # ══════════════════════════════════════════════════════════════════
    planning_launch = TimerAction(
        period=12.0,  # Wait for perception to initialize
        actions=[
            LogInfo(msg="Starting planning layer..."),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        planning_pkg, "launch", "planning.launch.py"
                    ])
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                }.items(),
            ),
        ],
    )

    # ══════════════════════════════════════════════════════════════════
    # Launch Description
    # ══════════════════════════════════════════════════════════════════
    return LaunchDescription([
        declare_sim_time,

        # Startup banner
        LogInfo(msg="═══════════════════════════════════════════════════════"),
        LogInfo(msg="  Vision-Based Pick & Place — Full System Launch"),
        LogInfo(msg="═══════════════════════════════════════════════════════"),

        # Layer 1: Simulation
        LogInfo(msg="[1/3] Starting simulation layer (Gazebo + xArm7)..."),
        simulation_launch,

        # Layer 2: Perception (8s delay)
        perception_launch,

        # Layer 3: Planning (12s delay)
        planning_launch,
    ])
