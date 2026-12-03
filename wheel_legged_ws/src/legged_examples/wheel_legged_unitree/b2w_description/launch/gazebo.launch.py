"""Spawn the B2W sensor model in Gazebo Fortress."""
import os
import tempfile
import math

import yaml
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit, OnProcessIO, OnShutdown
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
    ros2_control = actuated and LaunchConfiguration("ros2_control").perform(context) == "true"
    lidar = LaunchConfiguration("lidar").perform(context) == "true"
    environment = []
    controller_config = package_share / "config" / "ros2_controllers.yaml"
    if ros2_control:
        gains = [float(LaunchConfiguration(name).perform(context))
                 for name in ("leg_kp", "leg_kd", "wheel_kp", "wheel_kd")]
        if any(not math.isfinite(value) or value < 0.0 for value in gains):
            raise ValueError("Joint hold gains must be finite and non-negative")
        config = yaml.safe_load(controller_config.read_text())
        parameters = config["joint_command_controller"]["ros__parameters"]
        parameters["hold_kp"] = [gains[0], gains[0], gains[0], gains[2]] * 4
        parameters["hold_kd"] = [gains[1], gains[1], gains[1], gains[3]] * 4
        parameters["wbc_config"] = LaunchConfiguration("locomotion_config").perform(context)
        parameters["wbc_gait"] = LaunchConfiguration("gait").perform(context)
        parameters["wbc_hybrid"] = LaunchConfiguration("hybrid").perform(context).lower() == "true"
        parameters["wbc_enabled"] = LaunchConfiguration("wbc").perform(context).lower() == "true"
        # Keep the configuration available to the controller manager for its lifetime.
        config_file = tempfile.TemporaryFile(mode="w+")
        yaml.safe_dump(config, config_file)
        config_file.flush()
        controller_config = Path(f"/proc/{os.getpid()}/fd/{config_file.fileno()}")
        def remove_config(_context):
            config_file.close()
            return []
        environment.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_config)])))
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
            if ros2_control:
                ElementTree.SubElement(plugin, "actuate").text = "false"
                control = ElementTree.SubElement(robot, "ros2_control", name="legged_system", type="system")
                hardware = ElementTree.SubElement(control, "hardware")
                ElementTree.SubElement(hardware, "plugin").text = "legged_gazebo/LeggedHWSim"
                ElementTree.SubElement(hardware, "param", name="command_delay").text = "0.0"
                for leg in ("FR", "FL", "RR", "RL"):
                    for part, initial, limit in (("hip", 0.0, 200), ("thigh", 0.8, 200),
                                                  ("calf", -1.6, 320), ("foot", 0.0, 20)):
                        joint = ElementTree.SubElement(control, "joint", name=f"{leg}_{part}_joint")
                        for interface in ("position", "velocity", "kp", "kd", "effort"):
                            entry = ElementTree.SubElement(joint, "command_interface", name=interface)
                            if interface == "effort":
                                ElementTree.SubElement(entry, "param", name="min").text = str(-limit)
                                ElementTree.SubElement(entry, "param", name="max").text = str(limit)
                        for interface, value in (("position", initial), ("velocity", 0.0), ("effort", 0.0), ("applied_effort", 0.0)):
                            entry = ElementTree.SubElement(joint, "state_interface", name=interface)
                            ElementTree.SubElement(entry, "param", name="initial_value").text = str(value)
                control_plugin = ElementTree.SubElement(plugins, "plugin", filename="gz_ros2_control-system",
                                                       name="gz_ros2_control::GazeboSimROS2ControlPlugin")
                ElementTree.SubElement(control_plugin, "parameters").text = str(controller_config)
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
    server_args = "-s -v 2" if ros2_control else "-r -s -v 2"
    if headless:
        server_args += " --headless-rendering"

    control_startup = []
    if ros2_control:
        spawner = Node(package="controller_manager", executable="spawner",
                       arguments=["joint_command_controller", "joint_state_broadcaster", "state_joint_broadcaster", "--inactive", "--controller-manager", "/controller_manager",
                                  "--controller-manager-timeout", "120"], output="screen")
        def world_control(request):
            return ExecuteProcess(cmd=["ign", "service", "-s", f"/world/{world_name}/control",
                                       "--reqtype", "ignition.msgs.WorldControl", "--reptype", "ignition.msgs.Boolean",
                                       "--timeout", "5000", "--req", request], output="screen")
        warmup = world_control("pause: true, multi_step: 5")
        activation_step = world_control("pause: true, multi_step: 5")
        unpause = world_control("pause: false")
        activate = ExecuteProcess(cmd=["ros2", "service", "call", "/controller_manager/switch_controller",
            "controller_manager_msgs/srv/SwitchController",
            "{activate_controllers: [joint_command_controller, joint_state_broadcaster, state_joint_broadcaster], deactivate_controllers: [], strictness: 2, activate_asap: true, timeout: {sec: 10}}"], output="screen")
        saw_request = {"value": False}
        saw_success = {"value": False}
        def on_switch_output(event):
            output = event.text.decode(errors="replace")
            actions = []
            if not saw_request["value"] and "requester: making request:" in output:
                saw_request["value"] = True
                actions.append(activation_step)
            if not saw_success["value"] and "SwitchController_Response(ok=True)" in output:
                saw_success["value"] = True
                actions.append(unpause)
            return actions
        control_startup = [spawner,
            RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=[warmup])),
            RegisterEventHandler(OnProcessExit(target_action=warmup,
                                              on_exit=[TimerAction(period=0.1, actions=[activate])])),
            RegisterEventHandler(OnProcessIO(target_action=activate, on_stdout=on_switch_output))]

    return [
        *environment,
        *control_startup,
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
        DeclareLaunchArgument("locomotion_config", default_value=str(Path(get_package_share_directory("legged_controllers")) / "config" / "b2w" / "locomotion.yaml")),
        DeclareLaunchArgument("gait", default_value="wheel_legged_walk"),
        DeclareLaunchArgument("hybrid", default_value="true"),
        DeclareLaunchArgument("wbc", default_value="true"),
        DeclareLaunchArgument("actuated", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("ros2_control", default_value="false", choices=["true", "false"]),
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
