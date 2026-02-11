"""
display.launch.py
─────────────────
Purpose:
  Launch the xArm7 URDF in RViz2 for visualization and debugging.
  Starts robot_state_publisher + joint_state_publisher_gui + RViz2.
"""

import os
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # --- Paths ---
    pkg_share = FindPackageShare("xarm7_description")
    urdf_path = PathJoinSubstitution([pkg_share, "urdf", "xarm7_with_camera.urdf.xacro"])
    rviz_config = PathJoinSubstitution([pkg_share, "rviz", "config.rviz"])

    # --- Robot Description ---
    robot_description = {"robot_description": Command(["xacro ", urdf_path])}

    # --- Nodes ---
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    joint_state_publisher_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz2,
    ])
