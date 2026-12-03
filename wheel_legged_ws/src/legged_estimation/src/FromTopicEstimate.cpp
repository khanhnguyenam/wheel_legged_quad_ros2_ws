// Implements the simulator ground-truth estimator without changing its state convention.

#include "legged_estimation/FromTopiceEstimate.h"


namespace legged {
FromTopicStateEstimate::FromTopicStateEstimate(rclcpp_lifecycle::LifecycleNode::SharedPtr node, PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                                               const PinocchioEndEffectorKinematics& eeKinematics)
    : StateEstimateBase(node, std::move(pinocchioInterface), std::move(info), eeKinematics) {
  groundTruth_ = std::make_unique<GroundTruthOdometry>(
      *node_, "/ground_truth/state", rclcpp::QoS(10), GroundTruthTwistConvention::BodyVelocityEulerRates);
}

vector_t FromTopicStateEstimate::update(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  GroundTruthSample sample;
  if (!groundTruth_->readWorld(sample) || !sample.valid) return rbdState_;
  const auto& state = sample.world;
  const vector3_t zyx = quatToZyx(state.orientationWorldFromBody);
  const vector3_t& linearVelocityWorld = state.linearVelocityWorld;
  const vector3_t& angularVelocityWorld = state.angularVelocityWorld;
  updateAngular(zyx, angularVelocityWorld);
  updateLinear(state.positionWorld, linearVelocityWorld);

  const auto canonical = bodyOdometryFromEulerRates(*sample.raw, state);
  publishMsgs(canonical);

  return rbdState_;
}

}  // namespace legged
