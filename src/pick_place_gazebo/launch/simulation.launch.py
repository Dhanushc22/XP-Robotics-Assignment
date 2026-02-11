"""
simulation.launch.py
────────────────────
Purpose:
  Launch the Gazebo simulation environment with:
    1. Gazebo server + client with the pick_place_world
    2. Robot state publisher (xArm7 URDF)
    3. Spawn the xArm7 robot entity in Gazebo
    4. Joint state broadcaster + trajectory controllers
"""

import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # --- Arguments ---
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    world_name = LaunchConfiguration("world", default="pick_place_world.sdf")

    # --- Package paths ---
    gazebo_pkg = FindPackageShare("pick_place_gazebo")
    description_pkg = FindPackageShare("xarm7_description")
    bringup_pkg = FindPackageShare("pick_place_bringup")

    world_path = PathJoinSubstitution([gazebo_pkg, "worlds", world_name])
    urdf_path = PathJoinSubstitution([description_pkg, "urdf", "xarm7_with_camera.urdf.xacro"])
    controllers_yaml = PathJoinSubstitution([bringup_pkg, "config", "ros2_controllers.yaml"])

    # --- Robot description ---
    robot_description = {"robot_description": Command(["xacro ", urdf_path])}

    # --- Declare launch arguments ---
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation (Gazebo) clock",
    )

    declare_world = DeclareLaunchArgument(
        "world",
        default_value="pick_place_world.sdf",
        description="Gazebo world file name",
    )

    # --- Gazebo ---
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("gazebo_ros"),
                "launch",
                "gazebo.launch.py",
            ])
        ),
        launch_arguments={
            "world": world_path,
            "verbose": "false",
        }.items(),
    )

    # --- Robot State Publisher ---
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
    )

    # --- Spawn Robot in Gazebo ---
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "robot_description",
            "-entity", "xarm7",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.0",
        ],
        output="screen",
    )

    # --- Controller Manager: Joint State Broadcaster ---
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # --- Controller Manager: Arm Controller ---
    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # --- Controller Manager: Gripper Controller ---
    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # --- Ensure controllers are spawned AFTER joint_state_broadcaster ---
    delay_arm_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner],
        )
    )

    delay_gripper_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[gripper_controller_spawner],
        )
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_world,
        gazebo,
        robot_state_publisher,
        spawn_entity,
        joint_state_broadcaster_spawner,
        delay_arm_controller,
        delay_gripper_controller,
    ])
