"""
perception.launch.py
────────────────────
Purpose:
  Launch all perception-layer nodes:
    1. camera_node       — Image relay and health monitoring
    2. perception_node   — Red cube detection via OpenCV
    3. tf_broadcaster    — Object pose TF broadcasting + world frame transform
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # --- Arguments ---
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")

    # --- Config path ---
    pkg_share = FindPackageShare("pick_place_perception")
    params_file = PathJoinSubstitution([pkg_share, "config", "perception_params.yaml"])

    # --- Declare args ---
    declare_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use simulation clock"
    )

    # --- Camera Node ---
    camera_node = Node(
        package="pick_place_perception",
        executable="camera_node",
        name="camera_node",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
    )

    # --- Perception Node ---
    perception_node = Node(
        package="pick_place_perception",
        executable="perception_node",
        name="perception_node",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
    )

    # --- TF Broadcaster ---
    tf_broadcaster = Node(
        package="pick_place_perception",
        executable="tf_broadcaster",
        name="tf_broadcaster",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
    )

    return LaunchDescription([
        declare_sim_time,
        camera_node,
        perception_node,
        tf_broadcaster,
    ])
