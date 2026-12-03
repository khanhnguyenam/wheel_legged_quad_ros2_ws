"""Run the B2W wheel-legged planner and Paper 10 WWBC with Gazebo ground truth."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description = Path(get_package_share_directory("b2w_description"))
    controllers = Path(get_package_share_directory("legged_controllers"))
    defaults = {
        "gui": "true", "lidar": "true", "headless_rendering": "false", "wbc": "true",
        "hybrid": "true", "gait": "wheel_legged_walk", "circular_tires": "true", "ros2_control": "true",
        "world": str(description / "worlds" / "b2w_flat.world"),
        "locomotion_config": str(controllers / "config" / "b2w" / "locomotion.yaml"),
        "leg_kp": "1800.0", "leg_kd": "80.0", "wheel_kp": "35.0", "wheel_kd": "2.0",
    }
    simulator_arguments = ("gui", "lidar", "headless_rendering", "world", "circular_tires",
                           "leg_kp", "leg_kd", "wheel_kp", "wheel_kd", "ros2_control",
                           "wbc", "hybrid", "gait", "locomotion_config")
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(description / "launch" / "gazebo.launch.py")),
            launch_arguments={**{name: LaunchConfiguration(name) for name in simulator_arguments},
                              "actuated": "true"}.items(),
        ),
        Node(
            package="legged_controllers",
            executable="b2w_ground_truth_wbc",
            parameters=[LaunchConfiguration("locomotion_config"), {
                "hybrid": ParameterValue(LaunchConfiguration("hybrid"), value_type=bool),
                "gait": LaunchConfiguration("gait"),
            }],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration("wbc"), "' == 'true' and '",
                                                    LaunchConfiguration("ros2_control"), "' == 'false'"])),
            output="screen",
        ),
    ])
