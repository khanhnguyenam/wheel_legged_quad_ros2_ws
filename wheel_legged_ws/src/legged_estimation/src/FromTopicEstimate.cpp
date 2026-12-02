// Implements the simulator ground-truth estimator without changing its state convention.

#include "legged_estimation/FromTopiceEstimate.h"


namespace legged {
FromTopicStateEstimate::FromTopicStateEstimate(rclcpp_lifecycle::LifecycleNode::SharedPtr node, PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                                               const PinocchioEndEffectorKinematics& eeKinematics)
    : StateEstimateBase(node, std::move(pinocchioInterface), std::move(info), eeKinematics) {
  groundTruth_ = std::make_unique<GroundTruthOdometry>(*node_, "/ground_truth/state", rclcpp::QoS(10));
}

vector_t FromTopicStateEstimate::update(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  const auto buffered = groundTruth_->latest();
  if (!buffered) return rbdState_;
  nav_msgs::msg::Odometry odom = *buffered;
  GroundTruthBaseState state;
  if (!decodeGroundTruthOdometry(odom, GroundTruthTwistConvention::BodyVelocityEulerRates, state)) return rbdState_;
  const vector3_t zyx = quatToZyx(state.orientationWorldFromBody);
  const vector3_t& linearVelocityWorld = state.linearVelocityWorld;
  const vector3_t& angularVelocityWorld = state.angularVelocityWorld;
  updateAngular(zyx, angularVelocityWorld);
  updateLinear(state.positionWorld, linearVelocityWorld);

  odom.twist.twist.linear.x = linearVelocityWorld.x();
  odom.twist.twist.linear.y = linearVelocityWorld.y();
  odom.twist.twist.linear.z = linearVelocityWorld.z();
  odom.twist.twist.angular.x = angularVelocityWorld.x();
  odom.twist.twist.angular.y = angularVelocityWorld.y();
  odom.twist.twist.angular.z = angularVelocityWorld.z();

  publishMsgs(odom);

  return rbdState_;
}

}  // namespace legged
