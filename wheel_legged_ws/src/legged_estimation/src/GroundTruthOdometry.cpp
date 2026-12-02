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
  } else {
    state.linearVelocityWorld = linear;
    state.angularVelocityWorld = angular;
  }
  if (!state.linearVelocityWorld.allFinite() || !state.angularVelocityWorld.allFinite()) return false;
  result = state;
  return true;
}

}  // namespace legged
