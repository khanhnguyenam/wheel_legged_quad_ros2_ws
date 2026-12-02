#pragma once

#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>

#include <atomic>
#include <memory>
#include <string>
#include <utility>

namespace legged {

// The Gazebo OdometryPublisher and the B2W sensor plugin use different twist
// conventions despite both publishing nav_msgs/Odometry.
enum class GroundTruthTwistConvention { WorldVelocity, BodyVelocityEulerRates };

struct GroundTruthBaseState {
  Eigen::Vector3d positionWorld{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientationWorldFromBody{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d linearVelocityWorld{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angularVelocityWorld{Eigen::Vector3d::Zero()};
};

// Decode one sample without silently treating the two Gazebo sources as having
// identical twist frames. Returns false for non-finite or invalid pose data.
bool decodeGroundTruthOdometry(const nav_msgs::msg::Odometry& odom,
                              GroundTruthTwistConvention convention,
                              GroundTruthBaseState& result);

class GroundTruthOdometry {
 public:
  using Message = nav_msgs::msg::Odometry;

  template <typename Node>
  GroundTruthOdometry(Node& node, const std::string& topic, const rclcpp::QoS& qos) {
    subscription_ = node.template create_subscription<Message>(
        topic, qos, [this](Message::SharedPtr message) {
          buffer_.writeFromNonRT(std::move(message));
          ready_.store(true, std::memory_order_release);
        });
  }

  bool isReady() const { return ready_.load(std::memory_order_acquire); }

  Message::SharedPtr latest() {
    if (!isReady()) return {};
    const auto* sample = buffer_.readFromRT();
    return sample ? *sample : Message::SharedPtr{};
  }

 private:
  realtime_tools::RealtimeBuffer<Message::SharedPtr> buffer_;
  std::atomic_bool ready_{false};
  rclcpp::Subscription<Message>::SharedPtr subscription_;
};

}  // namespace legged
