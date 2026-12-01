# legged_interface

ROS 2 Humble port of the robot-specific OCS2 formulation from the original ROS1 package.

This package owns its `constraint`, `cost`, and `initialization` implementations, precomputation, and reference manager. Task/reference/gait files remain in `legged_controllers/config`; URDF and meshes remain in `legged_examples/legged_unitree/legged_unitree_description`, matching the ROS1 workspace layout.

Self-collision constraints use the ROS 2 port of `ocs2_self_collision`. WBC and estimator settings remain in `legged_controllers/config`, matching the ROS 1 package ownership.

Build and test:

```bash
source /opt/ros/humble/setup.bash
source ~/nnk_ws/wheel_legged_quad_ros2_ws/ocs2_humble_ws/install/setup.bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
colcon build --packages-select legged_interface --symlink-install
source install/setup.bash
ros2 run legged_interface legged_interface_smoke_test a1
```

Supported profiles are `a1`, `aliengo`, and `go1`. Pinocchio joint order is `LF, LH, RF, RH`; OCS2 contact order is independently `LF, RF, LH, RH`, matching the original source.
