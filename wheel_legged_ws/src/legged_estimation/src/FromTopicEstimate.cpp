// Implements the simulator ground-truth estimator without changing its state convention.

#include "legged_estimation/FromTopiceEstimate.h"

#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>

namespace legged {
FromTopicStateEstimate::FromTopicStateEstimate(rclcpp_lifecycle::LifecycleNode::SharedPtr node, PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                                               const PinocchioEndEffectorKinematics& eeKinematics)
    : StateEstimateBase(node, std::move(pinocchioInterface), std::move(info), eeKinematics) {
  sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/ground_truth/state", rclcpp::QoS(10),
      std::bind(&FromTopicStateEstimate::callback, this, std::placeholders::_1));
}

void FromTopicStateEstimate::callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  buffer_.writeFromNonRT(*msg);
  receivedOdometry_.store(true, std::memory_order_release);
}

vector_t FromTopicStateEstimate::update(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  const auto* buffered = buffer_.readFromRT();
  if (buffered == nullptr) {
    return rbdState_;
  }
  nav_msgs::msg::Odometry odom = *buffered;

  Eigen::Quaternion<scalar_t> orientation(odom.pose.pose.orientation.w, odom.pose.pose.orientation.x,
                                         odom.pose.pose.orientation.y, odom.pose.pose.orientation.z);
  orientation.normalize();
  const vector3_t zyx = quatToZyx(orientation);

  // Gazebo Fortress OdometryPublisher reports body-frame linear velocity and
  // (roll, pitch, yaw) derivatives. The ROS 1 p3d source used by this controller
  // reported both velocities in the world frame, which is the RBD-state convention.
  const vector3_t linearVelocityBody(odom.twist.twist.linear.x, odom.twist.twist.linear.y,
                                     odom.twist.twist.linear.z);
  const vector3_t linearVelocityWorld = orientation * linearVelocityBody;
  vector3_t zyxDerivatives;
  zyxDerivatives << odom.twist.twist.angular.z, odom.twist.twist.angular.y,
      odom.twist.twist.angular.x;
  const vector3_t angularVelocityWorld =
      getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<scalar_t>(zyx, zyxDerivatives);

  updateAngular(zyx, angularVelocityWorld);
  updateLinear(Eigen::Matrix<scalar_t, 3, 1>(odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z),
               linearVelocityWorld);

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
