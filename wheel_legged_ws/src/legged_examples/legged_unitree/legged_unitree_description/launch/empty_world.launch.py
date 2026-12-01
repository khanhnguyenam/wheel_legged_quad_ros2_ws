"""Selects a Unitree model and delegates to the common legged simulation startup."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_type = LaunchConfiguration("robot_type")
    common_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("legged_gazebo"), "launch", "legged_simulation.launch.py"])
        ),
        launch_arguments={
            "robot_type": robot_type,
            "description_package": "legged_unitree_description",
            "description_xacro": "urdf/robot.xacro",
            "xacro_arguments": ["robot_type:=", robot_type],
            "cheater": LaunchConfiguration("cheater"),
            "contact_source": LaunchConfiguration("contact_source"),
            "start_controller": LaunchConfiguration("start_controller"),
            "command_delay": LaunchConfiguration("command_delay"),
            "spawn_z": LaunchConfiguration("spawn_z"),
            "sensor_warmup_steps": LaunchConfiguration("sensor_warmup_steps"),
            "sensor_settle_time": LaunchConfiguration("sensor_settle_time"),
            "controller_settle_time": LaunchConfiguration("controller_settle_time"),
            "gz_args": LaunchConfiguration("gz_args"),
            "gui": LaunchConfiguration("gui"),
            "ign_partition": LaunchConfiguration("ign_partition"),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("robot_type", default_value="a1", description="a1, aliengo, or go1"),
        DeclareLaunchArgument("cheater", default_value="true"),
        DeclareLaunchArgument("contact_source", default_value="gazebo", choices=["gazebo", "shadow", "ncdm"]),
        DeclareLaunchArgument("start_controller", default_value="true"),
        DeclareLaunchArgument("command_delay", default_value="0.009"),
        DeclareLaunchArgument("spawn_z", default_value="0.34"),
        DeclareLaunchArgument("sensor_warmup_steps", default_value="5"),
        DeclareLaunchArgument("sensor_settle_time", default_value="0.05"),
        DeclareLaunchArgument("controller_settle_time", default_value="0.5"),
        DeclareLaunchArgument("gz_args", default_value="-v 2"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("ign_partition", default_value=f"unitree_{os.getpid()}"),
        common_launch,
    ])
