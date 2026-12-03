# Shared ros2_control joint interface

Both the point-foot controller and the wheel-legged torque controller command
joints through `legged_common/hardware_interface/HybridJointInterface.h`. Each
joint provides `position`, `velocity`, `kp`, `kd` and `effort` command
interfaces, plus `position` and `velocity` state interfaces. The common command
law is `effort + kp * (position_desired - position) + kd * (velocity_desired - velocity)`.

For Gazebo Fortress, both robots use the `legged_gazebo/LeggedHWSim`
`ros2_control` hardware plugin. It applies joint-specific effort limits from the
robot's URDF. The existing point-foot controller commands the hybrid interface
directly. The wheel-legged WWBC runs inside `legged/JointCommandController`;
its output reaches that controller through an in-process realtime buffer rather
than a torque topic. The controller claims the same interface, maps joints by
name, rejects invalid or out-of-limit efforts, and
switches from configured PD hold to torque over a configurable handover period.
When commands expire, it captures the measured joint positions and enters hold.
The controller reads joint positions and velocities directly from the hardware
state interfaces and transfers a timestamped, consistent snapshot to the WBC.
The WBC compares the snapshot timestamp with base odometry before solving.
`/joint_states` remains available for visualization; the standalone legacy
actuator path still subscribes to it. This hold is a simulation policy, not a
universal emergency stop.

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
`joint_command_controller` and `joint_state_broadcaster`. Joint names, effort
limits, hold gains, timeout and handover duration are configured in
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
`legged_estimation/GroundTruthOdometry` and receive `GroundTruthSample.world`,
containing world position, orientation, linear velocity and angular velocity.
The legged Gazebo odometry source publishes body-frame linear velocity and Euler
angle rates; its decoder converts those values to world velocities. Both robot
families now provide `/state/odometry`, whose pose is in `header.frame_id` and
whose linear and angular velocity are in `child_frame_id`, following the
[ROS Odometry message convention](https://github.com/ros2/common_interfaces/blob/humble/nav_msgs/msg/Odometry.msg).
For B2W this topic comes from Gazebo ground truth and is consumed by its WBC;
for legged robots it is produced by the selected estimator. The frame `odom`
used by the Kalman estimator is a local reference and is not automatically the
Gazebo `world` frame. A frame transform is required when comparing them.

The legged `/odom` alias and `/state/odometry` now both follow the common ROS contract. Euler-rate covariance is
transformed into child-frame twist covariance for ground truth. For the Kalman
estimator the linear twist covariance is rotated into body axes conditional on
its estimated attitude; orientation/velocity cross-correlation is not modeled.
The wheel-legged model converts world angular velocity to body axes only at the
Pinocchio model boundary, as required by its generalized state representation.
The wheel-legged planner node is `wheel_legged_wbc`; its source is
`WheelLeggedController.cpp`. Joint commands use the common hybrid hardware
interface. `/contact_probabilities` uses `legged_interface/msg/ContactProbabilities`
for both robot families, with names and values in FR, FL, RR, RL order. Current
simulation sources publish binary 0/1 contact decisions; they are not calibrated
probability estimates. The legged controller preserves its selected Gazebo or
NCDM contact source internally. `/terrain/contact_points` and `/wbc/output`
provide wheel-legged terrain and WBC data.

The B2W fast profile sets `wheel_legged.brake_footprint_preview: 1.0`. During a
wheel-legged stop, this centers the CoM stopping target on the predicted wheel
positions at the end of braking. The parameter accepts values from zero (the
previous current-footprint target) to one (the predicted stopping footprint).
The normal profile retains the previous default of zero. A gentler stop takes
more distance; the tested 1 m/s straight runs took approximately 0.75–0.96 m
from command release to the end of the three-second observation window.

## Contact order and common input

Contact arrays at the common boundary use FR, FL, RR, RL. OCS2 uses LF, RF,
LH, RH for its contact mode; `legged_common/LegOrder.hpp` provides the explicit
mapping. OCS2 joint order is separate and is resolved by name against the
Pinocchio model. `PlanarCommand` uses body-frame forward and lateral velocity
and yaw rate. Both WBCs use shared builders for friction pyramids and mapped
torque inequalities; their existing friction slopes and row ordering remain
unchanged. `/state_joint_broadcaster/dynamic_joint_states` exposes separate `effort`
and `applied_effort` interfaces for both simulated robot families. It may also
include sensor state interfaces; identify joints by name. Existing
`/joint_states` and `/dynamic_joint_states` retain their legacy semantics;
B2W legacy `/joint_states.effort` remains mapped to applied effort.

The two MPC and HQP implementations remain distinct: legged uses OCS2 SQP and
`HoQp`, while wheel-legged uses its trajectory optimizers and hierarchical QP.
The common interfaces and constraints do not make those solvers mathematically
interchangeable. The joint mapping is shared, but the complete dynamics APIs
still differ (Euler-coordinate OCS2 model versus Pinocchio free-flyer model).
