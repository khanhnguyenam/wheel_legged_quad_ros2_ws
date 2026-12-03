#pragma once

#include <Eigen/Geometry>

namespace legged {
// Pose and velocities of the body origin, expressed in the declared reference
// frame (world for ground truth; the estimator may use a local odom frame).
struct RobotBaseState {
  Eigen::Vector3d positionWorld{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientationWorldFromBody{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d linearVelocityWorld{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angularVelocityWorld{Eigen::Vector3d::Zero()};
};
}  // namespace legged
