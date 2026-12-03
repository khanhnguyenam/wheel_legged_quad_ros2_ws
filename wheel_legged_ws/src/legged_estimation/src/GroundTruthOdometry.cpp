#include <pinocchio/fwd.hpp>

#include "legged_estimation/GroundTruthOdometry.h"
#include "legged_estimation/StateEstimateBase.h"

#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>

namespace legged {

bool decodeGroundTruthOdometry(const nav_msgs::msg::Odometry& odom,
                              GroundTruthTwistConvention convention,
                              GroundTruthBaseState& result) {
  const auto& pose = odom.pose.pose;
  const auto& twist = odom.twist.twist;
  GroundTruthBaseState state;
  state.positionWorld = {pose.position.x, pose.position.y, pose.position.z};
  state.orientationWorldFromBody = {pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z};
  Eigen::Vector3d linear{twist.linear.x, twist.linear.y, twist.linear.z};
  Eigen::Vector3d angular{twist.angular.x, twist.angular.y, twist.angular.z};
  if (!state.positionWorld.allFinite() || !state.orientationWorldFromBody.coeffs().allFinite() ||
      state.orientationWorldFromBody.norm() < 1e-9 || !linear.allFinite() || !angular.allFinite()) return false;
  state.orientationWorldFromBody.normalize();
  if (convention == GroundTruthTwistConvention::BodyVelocityEulerRates) {
    state.linearVelocityWorld = state.orientationWorldFromBody * linear;
    const Eigen::Vector3d zyx = quatToZyx(state.orientationWorldFromBody);
    const Eigen::Vector3d derivatives{angular.z(), angular.y(), angular.x()};
    state.angularVelocityWorld = ocs2::getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<double>(zyx, derivatives);
  } else if (convention == GroundTruthTwistConvention::BodyVelocity) {
    state.linearVelocityWorld = state.orientationWorldFromBody * linear;
    state.angularVelocityWorld = state.orientationWorldFromBody * angular;
  } else {
    state.linearVelocityWorld = linear;
    state.angularVelocityWorld = angular;
  }
  if (!state.linearVelocityWorld.allFinite() || !state.angularVelocityWorld.allFinite()) return false;
  result = state;
  return true;
}

nav_msgs::msg::Odometry bodyOdometryFromEulerRates(const nav_msgs::msg::Odometry& raw,
                                                   const GroundTruthBaseState& world) {
  auto result = raw;
  const Eigen::Vector3d angularBody = world.orientationWorldFromBody.conjugate() * world.angularVelocityWorld;
  result.twist.twist.angular.x = angularBody.x();
  result.twist.twist.angular.y = angularBody.y();
  result.twist.twist.angular.z = angularBody.z();
  const auto zyx = quatToZyx(world.orientationWorldFromBody);
  const double yaw = zyx.x(), pitch = zyx.y();
  Eigen::Matrix3d worldFromRates;
  worldFromRates << std::cos(pitch) * std::cos(yaw), -std::sin(yaw), 0.0,
                    std::cos(pitch) * std::sin(yaw),  std::cos(yaw), 0.0,
                    -std::sin(pitch),                 0.0,           1.0;
  Eigen::Matrix<double, 6, 6> transform = Eigen::Matrix<double, 6, 6>::Identity();
  transform.bottomRightCorner<3, 3>() = world.orientationWorldFromBody.toRotationMatrix().transpose() * worldFromRates;
  using Covariance = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  const Eigen::Map<const Covariance> input(raw.twist.covariance.data());
  Eigen::Map<Covariance> output(result.twist.covariance.data());
  output = transform * input * transform.transpose();
  return result;
}

}  // namespace legged
