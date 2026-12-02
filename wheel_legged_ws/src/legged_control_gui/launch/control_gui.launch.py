"""Launch the command safety bridge and responsive Web control server."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    default_x = PythonExpression(["'1.22' if '", LaunchConfiguration("robot_type"), "' == 'b2w' else '0.3'"])
    default_y = "0.2"
    default_yaw = PythonExpression(["'0.25' if '", LaunchConfiguration("robot_type"), "' == 'b2w' else '0.2'"])
    robot_type = LaunchConfiguration("robot_type")
    robot_name = LaunchConfiguration("robot_name")
    server_address = LaunchConfiguration("server_address")
    server_port = LaunchConfiguration("server_port")

    max_linear_x = LaunchConfiguration("max_linear_x")
    max_linear_y = LaunchConfiguration("max_linear_y")
    max_angular_z = LaunchConfiguration("max_angular_z")

    common_limits = {
        "max_linear_x": max_linear_x,
        "max_linear_y": max_linear_y,
        "max_angular_z": max_angular_z,
    }

    return LaunchDescription([
            DeclareLaunchArgument("robot_type", default_value="a1"),
            DeclareLaunchArgument(
                "robot_name",
                default_value=robot_type,
            ),
            DeclareLaunchArgument(
                "server_address",
                default_value="127.42.37.19",
            ),
            DeclareLaunchArgument(
                "server_port",
                default_value="49371",
            ),
            DeclareLaunchArgument(
                "max_linear_x",
                default_value=default_x,
            ),
            DeclareLaunchArgument(
                "max_linear_y",
                default_value=default_y,
            ),
            DeclareLaunchArgument(
                "max_angular_z",
                default_value=default_yaw,
            ),
            Node(
                package="legged_control_gui",
                executable="command_bridge",
                name="legged_control_gui_bridge",
                output="screen",
                parameters=[
                    {
                        "robot_type": robot_type,
                        "command_timeout": 0.25,
                        "publish_rate": 20.0,
                        **common_limits,
                    }
                ],
            ),
            Node(
                package="legged_control_gui",
                executable="legged_control_web",
                name="legged_control_web_server",
                output="screen",
                parameters=[
                    {
                        "robot_name": robot_name,
                        "server_address": server_address,
                        "server_port": server_port,
                        "web_watchdog_timeout": 0.5,
                        **common_limits,
                    }
                ],
            ),
        ])
