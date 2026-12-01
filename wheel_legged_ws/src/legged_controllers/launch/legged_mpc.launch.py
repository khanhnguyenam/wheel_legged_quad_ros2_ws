"""Launch the standalone legged MPC and its model-based dummy plant."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_type = LaunchConfiguration("robot_type")
    description_package =LaunchConfiguration("description_package")
    urdf_relative_path = LaunchConfiguration("urdf_relative_path")

    return LaunchDescription([
        DeclareLaunchArgument("robot_type", default_value="a1"),
        DeclareLaunchArgument("description_package", default_value="legged_unitree_description"),
        DeclareLaunchArgument("urdf_relative_path", default_value=""),
        Node(
            package="legged_controllers",
            executable="legged_mpc",
            name="legged_mpc",
            output="screen",
            parameters=[
                {
                    "robot_type": robot_type,
                    "description_package": description_package,
                    "urdf_relative_path": urdf_relative_path,
                }
            ],
        ),
        Node(
            package="legged_controllers",
            executable="legged_dummy",
            name="legged_dummy",
            output="screen",
            parameters=[
                {
                    "robot_type": robot_type,
                    "description_package": description_package,
                    "urdf_relative_path": urdf_relative_path,
                }
            ],
        ),
    ])
