"""Runs the model-independent Gazebo, ros2_control, OCS2, and WBC startup sequence."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_type = LaunchConfiguration("robot_type")
    description_package = LaunchConfiguration("description_package")
    description_xacro = LaunchConfiguration("description_xacro")
    xacro_arguments = LaunchConfiguration("xacro_arguments")
    cheater = LaunchConfiguration("cheater")
    start_controller = LaunchConfiguration("start_controller")
    command_delay = LaunchConfiguration("command_delay")
    spawn_z = LaunchConfiguration("spawn_z")
    sensor_warmup_steps = LaunchConfiguration("sensor_warmup_steps")
    sensor_settle_time = LaunchConfiguration("sensor_settle_time")
    controller_settle_time = LaunchConfiguration("controller_settle_time")
    gz_args = LaunchConfiguration("gz_args")
    gui = LaunchConfiguration("gui")
    partition = LaunchConfiguration("ign_partition")

    regular_enabled = PythonExpression([
        "'", start_controller, "'.lower() == 'true' and '", cheater, "'.lower() != 'true'"
    ])
    cheater_enabled = PythonExpression([
        "'", start_controller, "'.lower() == 'true' and '", cheater, "'.lower() == 'true'"
    ])
    controller_disabled = PythonExpression(["'", start_controller, "'.lower() != 'true'"])

    description_resource_path = PathJoinSubstitution([FindPackageShare(description_package), ".."])
    ignition_resource_path = [description_resource_path, os.pathsep, os.environ.get("IGN_GAZEBO_RESOURCE_PATH", "")]
    gz_resource_path = [description_resource_path, os.pathsep, os.environ.get("GZ_SIM_RESOURCE_PATH", "")]

    robot_description = ParameterValue(
        Command([
            PathJoinSubstitution([FindExecutable(name="xacro")]), " ",
            PathJoinSubstitution([FindPackageShare(description_package), description_xacro]), " ",
            xacro_arguments,
            " use_sim:=true hardware_plugin:=legged_gazebo/LeggedHWSim command_delay:=", command_delay,
        ]),
        value_type=str,
    )
    world = PathJoinSubstitution([FindPackageShare("legged_gazebo"), "worlds", "empty_world.world"])

    # Start the server without -r so physics cannot advance during initialization.
    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={"gz_args": ["-s ", gz_args, " ", world], "on_exit_shutdown": "true"}.items(),
    )
    gazebo_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={"gz_args": "-g -v 2", "on_exit_shutdown": "true"}.items(),
        condition=IfCondition(gui),
    )
    state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}], output="screen",
    )
    spawn_robot = Node(
        package="ros_gz_sim", executable="create", name="spawn_legged_robot",
        arguments=["-topic", "robot_description", "-name", robot_type, "-z", spawn_z], output="screen",
    )
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/ground_truth/state@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        ], output="screen",
    )

    controller_parameters = PathJoinSubstitution([
        FindPackageShare("legged_controllers"), "config", robot_type, "controller.yaml"
    ])
    contact_parameters = PathJoinSubstitution([
        FindPackageShare("legged_controllers"), "config", "contact",
        PythonExpression(["'", LaunchConfiguration("contact_source"), ".yaml'"]),
    ])
    common_spawner_arguments = [
        "joint_state_broadcaster", "state_joint_broadcaster", "--controller-manager", "/controller_manager", "--inactive",
        "--controller-manager-timeout", "300", "--service-call-timeout", "300",
        "--param-file", controller_parameters, "--param-file", contact_parameters,
    ]
    regular_spawner = Node(
        package="controller_manager", executable="spawner", name="spawn_legged_controller",
        arguments=["legged_controller", *common_spawner_arguments],
        condition=IfCondition(regular_enabled), output="screen",
    )
    cheater_spawner = Node(
        package="controller_manager", executable="spawner", name="spawn_legged_cheater_controller",
        arguments=["legged_cheater_controller", *common_spawner_arguments],
        condition=IfCondition(cheater_enabled), output="screen",
    )

    def activation(controller_name, condition):
        return ExecuteProcess(
            cmd=[
                "ros2", "service", "call", "/controller_manager/switch_controller",
                "controller_manager_msgs/srv/SwitchController",
                "{activate_controllers: [joint_state_broadcaster, state_joint_broadcaster, " + controller_name + "], "
                "deactivate_controllers: [], strictness: 2, activate_asap: true, "
                "timeout: {sec: 10, nanosec: 0}}",
            ],
            condition=IfCondition(condition), output="screen",
        )

    activate_regular = activation("legged_controller", regular_enabled)
    activate_cheater = activation("legged_cheater_controller", cheater_enabled)

    def sensor_warmup(condition):
        return ExecuteProcess(
            cmd=[
                "ign", "service", "-s", "/world/empty/control",
                "--reqtype", "ignition.msgs.WorldControl", "--reptype", "ignition.msgs.Boolean",
                "--timeout", "10000", "--req", ["pause: true, multi_step: ", sensor_warmup_steps],
            ],
            condition=IfCondition(condition) if condition is not None else None,
            output="screen",
        )

    warmup_regular = sensor_warmup(regular_enabled)
    warmup_cheater = sensor_warmup(cheater_enabled)

    def controller_activation_step():
        return ExecuteProcess(
            cmd=[
                "ign", "service", "-s", "/world/empty/control",
                "--reqtype", "ignition.msgs.WorldControl", "--reptype", "ignition.msgs.Boolean",
                "--timeout", "10000", "--req", "pause: true, multi_step: 5",
            ],
            output="screen",
        )

    def unpause_action(condition=None):
        return ExecuteProcess(
            cmd=[
                "ign", "service", "-s", "/world/empty/control",
                "--reqtype", "ignition.msgs.WorldControl", "--reptype", "ignition.msgs.Boolean",
                "--timeout", "10000", "--req", "pause: false",
            ],
            condition=condition, output="screen",
        )

    def pause_action():
        return ExecuteProcess(
            cmd=[
                "ign", "service", "-s", "/world/empty/control",
                "--reqtype", "ignition.msgs.WorldControl", "--reptype", "ignition.msgs.Boolean",
                "--timeout", "10000", "--req", "pause: true",
            ],
            output="screen",
        )

    pause_world = pause_action()
    unpause_without_controller = unpause_action(IfCondition(controller_disabled))
    target_command = Node(
        package="legged_controllers", executable="legged_target_trajectories_publisher",
        name="legged_robot_target", parameters=[{"robot_type": robot_type}], output="screen",
    )

    def runtime_after_activation():
        return TimerAction(
            period=controller_settle_time,
            # The interactive gait command must own a terminal's stdin, so it
            # is intentionally run by the user in a second terminal.
            actions=[target_command],
        )

    def activation_after_warmup(activate_action):
        return TimerAction(
            period=sensor_settle_time,
            actions=[activate_action],
        )

    def activation_step_after_request(activate_action):
        request_seen = {"value": False}

        def on_stdout(event):
            text = event.text.decode(errors="replace")
            if not request_seen["value"] and "requester: making request:" in text:
                request_seen["value"] = True
                # A controller switch is applied from Gazebo's update loop. Run
                # exactly one paused step so on_activate() can compute the first
                # MPC policy without letting the uncontrolled robot free-fall.
                return [controller_activation_step()]
            return []

        return RegisterEventHandler(OnProcessIO(target_action=activate_action, on_stdout=on_stdout))

    def start_runtime_after_activation_success(activate_action):
        output_buffer = {"text": ""}
        started = {"value": False}

        def on_stdout(event):
            output_buffer["text"] = (output_buffer["text"] + event.text.decode(errors="replace"))[-2048:]
            if not started["value"] and "SwitchController_Response(ok=True)" in output_buffer["text"]:
                started["value"] = True
                return [unpause_action(), runtime_after_activation()]
            return []

        return RegisterEventHandler(OnProcessIO(target_action=activate_action, on_stdout=on_stdout))

    return LaunchDescription([
        DeclareLaunchArgument("robot_type"),
        DeclareLaunchArgument("description_package"),
        DeclareLaunchArgument("description_xacro"),
        DeclareLaunchArgument("xacro_arguments", default_value=""),
        DeclareLaunchArgument("cheater", default_value="true"),
        DeclareLaunchArgument("contact_source", default_value="gazebo", choices=["gazebo", "shadow", "ncdm"]),
        DeclareLaunchArgument("start_controller", default_value="true"),
        DeclareLaunchArgument("command_delay", default_value="0.009"),
        DeclareLaunchArgument("spawn_z"),
        DeclareLaunchArgument("sensor_warmup_steps", default_value="5"),
        DeclareLaunchArgument("sensor_settle_time", default_value="0.05"),
        DeclareLaunchArgument("controller_settle_time", default_value="0.5"),
        DeclareLaunchArgument("gz_args", default_value="-v 2"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("ign_partition", default_value=f"legged_{os.getpid()}"),
        SetEnvironmentVariable("IGN_PARTITION", partition),
        SetEnvironmentVariable("GZ_PARTITION", partition),
        SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", ignition_resource_path),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gz_resource_path),
        gazebo_server, gazebo_gui, bridge, state_publisher, pause_world,
        RegisterEventHandler(OnProcessExit(
            target_action=pause_world,
            on_exit=[spawn_robot],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_robot,
            on_exit=[regular_spawner, cheater_spawner, unpause_without_controller],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=regular_spawner,
            on_exit=[warmup_regular],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=cheater_spawner,
            on_exit=[warmup_cheater],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=warmup_regular,
            on_exit=[activation_after_warmup(activate_regular)],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=warmup_cheater,
            on_exit=[activation_after_warmup(activate_cheater)],
        )),
        activation_step_after_request(activate_regular),
        activation_step_after_request(activate_cheater),
        start_runtime_after_activation_success(activate_regular),
        start_runtime_after_activation_success(activate_cheater),
    ])
