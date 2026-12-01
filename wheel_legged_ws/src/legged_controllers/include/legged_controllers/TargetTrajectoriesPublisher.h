// Converts ROS 2 pose and velocity commands into OCS2 target trajectories.

#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_ros2_interfaces/command/TargetTrajectoriesRosPublisher.h>
#include <ocs2_ros2_msgs/msg/mpc_observation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace legged {
using namespace ocs2;

class TargetTrajectoriesPublisher final {
 public:
  using CmdToTargetTrajectories =
      std::function<TargetTrajectories(const vector_t& command, const SystemObservation& observation)>;

  TargetTrajectoriesPublisher(rclcpp::Node::SharedPtr node, const std::string& topicPrefix,
                              CmdToTargetTrajectories goalToTargetTrajectories,
                              CmdToTargetTrajectories cmdVelToTargetTrajectories);

 private:
  CmdToTargetTrajectories goalToTargetTrajectories_;
  CmdToTargetTrajectories cmdVelToTargetTrajectories_;
  std::unique_ptr<TargetTrajectoriesRosPublisher> targetTrajectoriesPublisher_;

  rclcpp::Subscription<ocs2_ros2_msgs::msg::MpcObservation>::SharedPtr observationSub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goalSub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSub_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener tfListener_;

  mutable std::mutex latestObservationMutex_;
  SystemObservation latestObservation_;

  std::mutex commandMutex_;
  vector_t filteredVelocityCommand_{vector_t::Zero(4)};
  scalar_t lastVelocityCommandTime_{-1.0};
  scalar_t maxLinearX_{};
  scalar_t maxLinearY_{};
  scalar_t maxAngularZ_{};
  scalar_t maxLinearAcceleration_{};
  scalar_t maxAngularAcceleration_{};
};

}  // namespace legged
