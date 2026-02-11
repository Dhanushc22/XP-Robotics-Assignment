"""
planning.launch.py
──────────────────
Purpose:
  Launch all planning-layer nodes:
    1. task_planner_node       — Symbolic TAMP orchestrator
    2. motion_planner_node     — MoveIt 2 interface
    3. gripper_controller_node — Gripper open/close services
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # --- Arguments ---
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")

    # --- Config path ---
    pkg_share = FindPackageShare("pick_place_planning")
    params_file = PathJoinSubstitution([pkg_share, "config", "planning_params.yaml"])

    # --- Declare args ---
    declare_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use simulation clock"
    )

    # --- Task Planner Node ---
    task_planner = Node(
        package="pick_place_planning",
        executable="task_planner_node",
        name="task_planner_node",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
    )

    # --- Motion Planner Node ---
    motion_planner = Node(
        package="pick_place_planning",
        executable="motion_planner_node",
        name="motion_planner_node",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
    )

    # --- Gripper Controller Node ---
    gripper_controller = Node(
        package="pick_place_planning",
        executable="gripper_controller_node",
        name="gripper_controller_node",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
    )

    return LaunchDescription([
        declare_sim_time,
        task_planner,
        motion_planner,
        gripper_controller,
    ])
