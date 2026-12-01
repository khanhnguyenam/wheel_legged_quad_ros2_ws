# Wheel-Legged Quadruped ROS 2 Workspace

This repo is developed based on [legged_control of ETH Zurich](https://github.com/leggedrobotics/legged_control.git).
ROS 2 Humble simulation and control workspace for the Unitree B2W and several
quadruped models. The B2W controller combines Pinocchio, online wheel and base
trajectory optimization, and a hierarchical whole-body controller. It uses
Gazebo ground truth for base state and wheel contacts.

## Repository layout

```text
ocs2_humble_ws/src/ocs2/       Modified OCS2 ROS 2 sources
wheel_legged_ws/
  src/legged_common/           Shared types and geometry
  src/legged_interface/        Robot models, gait and trajectory optimization
  src/legged_wbc/              Whole-body control and QP solvers
  src/legged_controllers/      B2W and legged controllers, gait and teleop
  src/legged_estimation/       State and contact estimation
  src/legged_gazebo/           Gazebo systems and simulation launch files
  src/legged_control_gui/      Browser control interface
  src/legged_examples/         Robot descriptions, meshes and launch files
  src/qpoases_catkin/          qpOASES package
  docs/                        Papers and project reference documents
  source_env.sh                ROS and overlay environment setup
```

The OCS2 and ANYmal directories contain local ROS 2 changes included in this
repository. Build artifacts are generated locally in each workspace.

## Platform and dependencies

The tested environment is Ubuntu 22.04 x86-64, ROS 2 Humble, Gazebo Fortress,
Pinocchio 3.9.0 and Coal 3.0.2. A desktop session with graphics support is
needed for the Gazebo window. Internet access is needed during the first OCS2
builds to download BLASFEO, HPIPM and qpOASES.

1. Install [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html), including the ROS apt repository.
2. Install the build tools, ROS control packages and Gazebo integration.

   ```bash
   sudo apt update
   sudo apt install -y git cmake build-essential curl lsb-release \
     python3-colcon-common-extensions python3-rosdep python3-aiohttp \
     libboost-all-dev libeigen3-dev liblcm-dev liburdfdom-dev \
     libtinyxml2-dev libyaml-cpp-dev liboctomap-dev \
     ros-humble-ros-gz ros-humble-gz-ros2-control \
     ros-humble-ros2-control ros-humble-ros2-controllers \
     ros-humble-xacro ros-humble-robot-state-publisher \
     ros-humble-joint-state-publisher-gui ros-humble-rviz2
   ```

3. Configure [robotpkg](https://stack-of-tasks.github.io/pinocchio/download.html) and install the versions used on the development machine.

   ```bash
   sudo mkdir -p /etc/apt/keyrings
   curl -fsSL http://robotpkg.openrobots.org/packages/debian/robotpkg.asc \
     | sudo tee /etc/apt/keyrings/robotpkg.asc > /dev/null
   echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/robotpkg.asc] http://robotpkg.openrobots.org/packages/debian/pub jammy robotpkg" \
     | sudo tee /etc/apt/sources.list.d/robotpkg.list
   sudo apt update
   sudo apt install -y robotpkg-pinocchio=3.9.0 robotpkg-py310-pinocchio=3.9.0 \
     robotpkg-coal=3.0.2 robotpkg-py310-coal=3.0.2
   ```

4. Initialize rosdep once and update its package index.

   ```bash
   if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
     sudo rosdep init
   fi
   rosdep update --rosdistro humble
   ```

## Clone and install remaining dependencies

Clone the private repository using an account with access. HTTPS cloning may
require GitHub authentication.

```bash
mkdir -p ~/nnk_ws
cd ~/nnk_ws
git clone https://github.com/khanhnguyenam/wheel_legged_quad_ros2_ws.git
cd wheel_legged_quad_ros2_ws/ocs2_humble_ws
source ../wheel_legged_ws/source_env.sh
export GZ_VERSION=fortress
mapfile -t wheel_ocs_paths < <(colcon list --packages-up-to \
  ocs2_legged_robot_ros ocs2_self_collision_visualization --paths-only)
rosdep install --from-paths "${wheel_ocs_paths[@]}" ../wheel_legged_ws/src \
  --ignore-src --rosdistro humble -r -y \
  --skip-keys="pinocchio coal hpp-fcl cmake_clang_tools cmake_modules ocs2_robotic_assets"
```

The skipped Pinocchio and Coal packages are installed through robotpkg above.
The remaining skipped keys are ROS 1 or optional dependencies outside the
selected ROS 2 build. If a system package cannot be resolved, inspect the
reported key and install the corresponding Humble or Ubuntu package.

## Build

Use a clean terminal. `source_env.sh` clears conflicting Conda and ROS overlays
and configures `/opt/openrobots`. Build OCS2 before the robot workspace.

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/ocs2_humble_ws
source ../wheel_legged_ws/source_env.sh
export GZ_VERSION=fortress
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential \
  --packages-up-to ocs2_legged_robot_ros ocs2_self_collision_visualization \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_TESTING=OFF \
    -DPython3_EXECUTABLE=/usr/bin/python3

cd ../wheel_legged_ws
source ./source_env.sh
export GZ_VERSION=fortress
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
source ./source_env.sh
```

`source_env.sh` sources both local install overlays when present. Repeat the
last `source` command in each terminal used to run ROS commands.

## Run B2W with the browser GUI

Start the simulator and GUI server in one terminal.

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
ros2 launch legged_control_gui simulation_gui.launch.py robot:=b2w
```

Open the control page in a second terminal or enter the address in a browser.

```bash
xdg-open http://127.0.0.1:8080
```

Wait for the robot to settle, select **Enable Control**, then choose a gait.
`W/S` command forward/reverse, `A/D` lateral motion, and `Q/E` yaw. Use the
joystick and yaw slider as alternatives. The **Command scale** slider adjusts
the command magnitude. Release the forward key to ramp the command down.
**Stop** or `Space` immediately sends a zero-velocity command and requests
`stance`. Stop the launch with `Ctrl+C`.

To run the fast configuration, stop the previous launch and start:

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
ros2 launch legged_control_gui simulation_gui.launch.py robot:=b2w profile:=fast
```

Choose `wheel_legged_trot`, set **Command scale** to 82%, and hold `W` to
request approximately 1.0 m/s. Use `A/D` to request lateral trot. The measured
lateral speed is currently below the requested speed. A simultaneous forward
and lateral command selects `static_walk` and limits the lateral command to
0.04 m/s. Yaw takes priority over lateral input. When switching direction at
speed, release the forward command and let the robot slow down first.

Optional launch arguments include `gui:=false` for headless Gazebo,
`lidar:=false` to disable the B2W LiDAR and `server_port:=8081` to select a
different GUI port. The default GUI server address is `127.0.0.1`.

## Run legged models

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
ros2 launch legged_control_gui simulation_gui.launch.py robot:=a1
```

Open `http://127.0.0.1:8080`, enable control and choose a gait. Supported robot
values are `a1`, `aliengo`, `go1` and `anymal_c`. The default `cheater:=true`
uses Gazebo ground truth for the base state. Append `cheater:=false` to use the
legged state estimator.

For direct launch without the web GUI:

```bash
ros2 launch legged_unitree_description empty_world.launch.py robot_type:=a1 cheater:=true
ros2 launch anymal_c_simple_description empty_world.launch.py
```

Run these in separate simulator sessions.

## B2W terminal teleoperation

Start Gazebo in terminal 1:

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
ros2 launch legged_gazebo b2w_pipeline.launch.py gait:=wheel_legged_walk
```

In terminal 2:

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
ros2 run legged_controllers b2w_teleop --ros-args -p speed:=0.065 -p turn:=0.14
```

The teleop program prints its key bindings. Its stop behavior differs from the
GUI ramp. Run only one velocity-command publisher at a time.

## Topics and contact evaluation

B2W publishes `/joint_states`, `/imu/data`, `/pointcloud`,
`/wheel_contact_probabilities`, `/b2w/controller_odometry` and
`/b2w/wbc_output`. For example:

```bash
ros2 topic list
ros2 topic echo /b2w/wbc_output
ros2 topic hz /joint_states
```

The B2W controller uses Gazebo ground truth. For legged contact estimation,
`contact_source:=gazebo`, `shadow` or `ncdm` selects the contact source. The
`shadow` mode publishes `/ncdm/contact_comparison` while using Gazebo contacts.
In each four-foot record, the fields contain normal force, probability,
validity, estimated stance and Gazebo contact, followed by tangential forces.
For A1 the contact order is LF, LH, RF, RH. The diagnostic rate is configured
with `ncdm.diagnostics_rate_hz`.

## Verification

Build the robot workspace with tests enabled, then run:

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
colcon test --packages-select legged_interface legged_wbc --event-handlers console_direct+
colcon test-result --verbose
ros2 run legged_interface legged_interface_smoke_test a1
```

The B2W experiments and tests use simulation. Behavior on another machine
will depend on real-time performance, package versions and Gazebo settings.

## References

The research papers and project planning documents are under
[`wheel_legged_ws/docs`](wheel_legged_ws/docs). The controller and planner use
those documents alongside the existing OCS2 and legged-control implementation.
