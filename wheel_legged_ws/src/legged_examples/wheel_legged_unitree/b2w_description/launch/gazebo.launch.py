"""Spawn the B2W sensor model in Gazebo Fortress."""
import os
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_simulation(context, package_share):
    world = Path(LaunchConfiguration("world").perform(context)).expanduser().resolve(strict=True)
    world_name = ElementTree.parse(world).getroot().find("world").attrib["name"]
    gz_launch = Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py"

    # Absolute mesh paths let the simulator resolve assets independently of the ROS overlay.
    urdf = (package_share / "urdf" / "b2w_description.urdf").read_text()
    actuated = LaunchConfiguration("actuated").perform(context) == "true"
    lidar = LaunchConfiguration("lidar").perform(context) == "true"
    environment = []
    if actuated or not lidar:
        robot = ElementTree.fromstring(urdf)
        if not lidar:
            sensor = robot.find("./gazebo[@reference='lidar_link']")
            robot.remove(sensor)
        if actuated:
            plugins = robot.find("./gazebo[plugin]")
            plugins.remove(plugins.find("./plugin[@filename='ignition-gazebo-joint-state-publisher-system']"))
            plugin = ElementTree.SubElement(plugins, "plugin", filename="libb2w_actuator_system.so",
                                            name="legged_gazebo::B2WActuatorSystem")
            for setting in ("leg_kp", "leg_kd", "wheel_kp", "wheel_kd"):
                ElementTree.SubElement(plugin, setting).text = LaunchConfiguration(setting).perform(context)
            if LaunchConfiguration("circular_tires").perform(context) == "true":
                for leg, radius, offset in (("FR", .11371, -.04262), ("FL", .11402, .04319),
                                            ("RR", .11371, -.04262), ("RL", .11402, .04319)):
                    collision = robot.find(f"./link[@name='{leg}_foot']/collision")
                    collision.find("origin").attrib.update(xyz=f"0 {offset} 0", rpy="-1.57079632679 0 0")
                    shape = collision.find("geometry")
                    shape.clear()
                    ElementTree.SubElement(shape, "cylinder", radius=str(radius), length="0.045")
            plugin_dir = str(Path(get_package_prefix("legged_gazebo")) / "lib")
            for variable in ("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", "GZ_SIM_SYSTEM_PLUGIN_PATH"):
                paths = [plugin_dir, os.environ.get(variable, "")]
                environment.append(SetEnvironmentVariable(variable, os.pathsep.join(filter(None, paths))))
        urdf = ElementTree.tostring(robot, encoding="unicode")
    sim_description = urdf.replace("package://b2w_description/", package_share.as_uri() + "/")

    headless = LaunchConfiguration("headless_rendering").perform(context).lower() == "true"
    server_args = "-r -s -v 2"
    if headless:
        server_args += " --headless-rendering"

    return [
        *environment,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_launch)),
            launch_arguments={"gz_args": f'{server_args} "{world}"',
                              "on_exit_shutdown": "true"}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_launch)),
            launch_arguments={"gz_args": "-g -v 2"}.items(),
            condition=IfCondition(LaunchConfiguration("gui")),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": urdf, "use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-world", world_name, "-name", "b2w", "-string", sim_description,
                       "-z", LaunchConfiguration("spawn_z")],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": str(package_share / "config" / "fortress_bridge.yaml")}],
            output="screen",
        ),
    ]


def generate_launch_description():
    package_share = Path(get_package_share_directory("b2w_description"))
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("headless_rendering", default_value="false"),
        DeclareLaunchArgument("actuated", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("lidar", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("circular_tires", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("leg_kp", default_value="1800.0"),
        DeclareLaunchArgument("leg_kd", default_value="80.0"),
        DeclareLaunchArgument("wheel_kp", default_value="35.0"),
        DeclareLaunchArgument("wheel_kd", default_value="2.0"),
        DeclareLaunchArgument("spawn_z", default_value="0.63"),
        DeclareLaunchArgument("world", default_value=str(package_share / "worlds" / "b2w_empty.world")),
        OpaqueFunction(function=launch_simulation, args=[package_share]),
    ])
