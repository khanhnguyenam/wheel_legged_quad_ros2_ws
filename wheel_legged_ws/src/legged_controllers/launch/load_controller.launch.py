"""Loads the OCS2/WBC controller and starts gait and target command publishers."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_type = LaunchConfiguration("robot_type")
    cheater = LaunchConfiguration("cheater")
    controller_parameters = PathJoinSubstitution([
        FindPackageShare("legged_controllers"), "config", robot_type, "controller.yaml"
    ])
    return LaunchDescription([
        DeclareLaunchArgument("robot_type", default_value="a1"),
        DeclareLaunchArgument("cheater", default_value="false"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "legged_controller", "--activate-as-group",
                        "--controller-manager", "/controller_manager",
                        "--controller-manager-timeout", "300", "--service-call-timeout", "300",
                        "--param-file", controller_parameters],
             condition=UnlessCondition(cheater), output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "legged_cheater_controller", "--activate-as-group",
                        "--controller-manager", "/controller_manager",
                        "--controller-manager-timeout", "300", "--service-call-timeout", "300",
                        "--param-file", controller_parameters],
             condition=IfCondition(cheater), output="screen"),
        Node(package="legged_controllers", executable="legged_gait_command",
             name="legged_robot_mpc_mode_schedule", parameters=[{"robot_type": robot_type}], output="screen"),
        Node(package="legged_controllers", executable="legged_target_trajectories_publisher",
             name="legged_robot_target", parameters=[{"robot_type": robot_type}], output="screen"),
    ])
