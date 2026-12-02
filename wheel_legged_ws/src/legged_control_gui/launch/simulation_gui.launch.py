"""Start a robot simulation together with the web control interface."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def simulation(context):
    robot = LaunchConfiguration("robot").perform(context)
    gui = LaunchConfiguration("gui")
    if robot == "b2w":
        package = "legged_gazebo"
        filename = "b2w_pipeline.launch.py"
        arguments = {"gui": gui, "lidar": LaunchConfiguration("lidar"),
                     "gait": LaunchConfiguration("gait"),
                     "locomotion_config": LaunchConfiguration("locomotion_config")}
    elif robot == "anymal_c":
        package = "anymal_c_simple_description"
        filename = "empty_world.launch.py"
        arguments = {"gui": gui, "cheater": LaunchConfiguration("cheater")}
    else:
        package = "legged_unitree_description"
        filename = "empty_world.launch.py"
        arguments = {"robot_type": robot, "gui": gui, "cheater": LaunchConfiguration("cheater")}
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", filename])),
        launch_arguments=arguments.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="b2w", choices=["b2w", "a1", "aliengo", "go1", "anymal_c"]),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("cheater", default_value="true"),
        DeclareLaunchArgument("gait", default_value="wheel_legged_walk"),
        DeclareLaunchArgument("profile", default_value="normal", choices=["normal", "fast"]),
        DeclareLaunchArgument("locomotion_config", default_value=PathJoinSubstitution([
            FindPackageShare("legged_controllers"), "config", "b2w",
            PythonExpression(["'wheel_legged_trot_fast.yaml' if '", LaunchConfiguration("profile"), "' == 'fast' else 'locomotion.yaml'"])])),
        DeclareLaunchArgument("server_address", default_value="127.42.37.19"),
        DeclareLaunchArgument("server_port", default_value="49371"),
        OpaqueFunction(function=simulation),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("legged_control_gui"), "launch", "control_gui.launch.py"])),
            launch_arguments={"robot_type": LaunchConfiguration("robot"),
                              "server_address": LaunchConfiguration("server_address"),
                              "server_port": LaunchConfiguration("server_port"),
                              "max_linear_x": PythonExpression(["'1.22' if '", LaunchConfiguration("robot"), "' == 'b2w' and '", LaunchConfiguration("profile"), "' == 'fast' else '0.5' if '", LaunchConfiguration("robot"), "' == 'b2w' else '0.3'"])}.items()),
    ])
