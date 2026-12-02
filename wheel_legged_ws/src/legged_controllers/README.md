# legged_controllers

This package contains the ROS 2 lifecycle controller that runs the original state-estimation, in-process OCS2 MPC, WBC, safety checking, and hybrid joint-command pipeline.

It also owns the original task, gait, reference, and joystick configuration for A1, Aliengo, and Go1. Standalone MPC, dummy MRT, gait-command, target-command, and joystick nodes are built from this package.


Robot chân dùng vận tốc theo thân và đạo hàm góc Euler, còn B2W dùng vận tốc theo hệ thế giới.