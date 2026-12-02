# Shared ros2_control joint interface

Both the point-foot controller and the wheel-legged torque controller command
joints through `legged_common/hardware_interface/HybridJointInterface.h`. Each
joint provides `position`, `velocity`, `kp`, `kd` and `effort` command
interfaces, plus `position` and `velocity` state interfaces. The common command
law is `effort + kp * (position_desired - position) + kd * (velocity_desired - velocity)`.

For Gazebo Fortress, both robots use the `legged_gazebo/LeggedHWSim`
`ros2_control` hardware plugin. It applies joint-specific effort limits from the
robot's URDF. The existing point-foot controller commands the hybrid interface
directly. The B2W WWBC publishes its feedforward efforts to
`legged/JointCommandController`, which claims that same interface. The
controller maps joints by name, rejects invalid or out-of-limit efforts, and
switches from configured PD hold to torque over a configurable handover period.
When commands expire, it captures the measured joint positions and enters hold.
This hold is a simulation policy, not a universal emergency stop.

For B2W, `joint_state_broadcaster` publishes `/joint_states`; its `effort` field
is mapped to the simulated **applied command** after limiting, rather than an
independent torque sensor measurement. The B2W Gazebo plugin supplies the
simulated ground-truth odometry, contacts and terrain contact points. IMU and
LiDAR remain Gazebo sensor topics.

B2W uses this path by default:

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
ros2 launch legged_control_gui simulation_gui.launch.py robot:=b2w
```

For diagnosis, `ros2 control list_controllers` should show active
`joint_command_controller` and `joint_state_broadcaster`. The controller topic,
names, effort limits, hold gains, timeout and handover duration are configured in
`b2w_description/config/ros2_controllers.yaml`. The `ros2_control:=false` option
on `b2w_pipeline.launch.py` temporarily retains the legacy simulator actuator
for comparison. Do not run both actuator paths against the same joints.

## Other robots and physical hardware

The controller itself does not hard-code the robot's number or names of joints;
provide a corresponding configuration and a hardware plugin exporting the five
command and two state interfaces for each joint. Controller names and hardware
interfaces are claimed exclusively by `controller_manager`. The current B2W
simulation launch and its sensor plugin still describe the B2W's 16 joints and
four contacts; another robot needs its own description and sensor configuration.

The wheel-legged Pinocchio model accepts `robot.urdf_path`, `robot.joint_names`,
`robot.wheel_frames`, `robot.hip_positions_m`, `robot.geometry_m`,
`robot.wheel_radius_m` and `robot.tread_offset_m` as startup parameters. The
current WWBC model assumes four legs with hip, thigh, calf and wheel joints in
FR, FL, RR, RL order. Geometry values follow `OffsetWheelGeometry` declaration
order. Defaults remain the B2W model.

Real hardware requires its own `ros2_control` hardware driver, motor protocol,
state and torque-limit handling, watchdog and fault handling. Torque mode,
PD-hold behavior and control timing must be validated for the actual actuators;
this implementation has only been tested in simulation.

## Ground-truth source and braking

Both controller families consume odometry through
`legged_estimation/GroundTruthOdometry`. The existing legged Gazebo source
publishes body-frame linear velocity and Euler-angle rates; the B2W sensor source
publishes world-frame linear and angular velocity. The shared decoder explicitly
selects the appropriate convention and converts both to world-frame velocity.
Joint and contact handling remains specific to each controller. The ROS node and
executable `b2w_ground_truth_wbc` retain their existing names for compatibility;
the controller source is `WheelLeggedController.cpp`.

The B2W fast profile sets `wheel_legged.brake_footprint_preview: 1.0`. During a
wheel-legged stop, this centers the CoM stopping target on the predicted wheel
positions at the end of braking. The parameter accepts values from zero (the
previous current-footprint target) to one (the predicted stopping footprint).
The normal profile retains the previous default of zero. A gentler stop takes
more distance; the tested 1 m/s straight runs took approximately 0.75–0.96 m
from command release to the end of the three-second observation window.
