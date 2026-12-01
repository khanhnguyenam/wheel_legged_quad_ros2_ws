// Reads floating-base pose and velocity directly from a simulator ground-truth odometry topic.

#include "legged_estimation/StateEstimateBase.h"

#include <atomic>
#include <realtime_tools/realtime_buffer.hpp>

#pragma once
namespace legged {
using namespace ocs2;

class FromTopicStateEstimate : public StateEstimateBase {
 public:
  FromTopicStateEstimate(rclcpp_lifecycle::LifecycleNode::SharedPtr node, PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                         const PinocchioEndEffectorKinematics& eeKinematics);

  void updateImu(const Eigen::Quaternion<scalar_t>& quat, const vector3_t& angularVelLocal, const vector3_t& linearAccelLocal,
                 const matrix3_t& orientationCovariance, const matrix3_t& angularVelCovariance,
                 const matrix3_t& linearAccelCovariance) override{};

  vector_t update(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  bool isReady() const override { return receivedOdometry_.load(std::memory_order_acquire); }

 private:
  void callback(const nav_msgs::msg::Odometry::SharedPtr msg);

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  realtime_tools::RealtimeBuffer<nav_msgs::msg::Odometry> buffer_;
  std::atomic_bool receivedOdometry_{false};
};

}  // namespace legged
