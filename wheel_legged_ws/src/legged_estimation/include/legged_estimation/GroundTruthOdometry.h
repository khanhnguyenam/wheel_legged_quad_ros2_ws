#pragma once

#include <legged_common/RobotBaseState.hpp>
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
enum class GroundTruthTwistConvention { WorldVelocity, BodyVelocity, BodyVelocityEulerRates };

using GroundTruthBaseState = RobotBaseState;

// Decode one sample without silently treating the two Gazebo sources as having
// identical twist frames. Returns false for non-finite or invalid pose data.
bool decodeGroundTruthOdometry(const nav_msgs::msg::Odometry& odom,
                              GroundTruthTwistConvention convention,
                              GroundTruthBaseState& result);

// Convert Gazebo's body linear velocity and Euler rates to ROS child-frame
// velocity, including the full covariance and cross-covariance transformation.
nav_msgs::msg::Odometry bodyOdometryFromEulerRates(const nav_msgs::msg::Odometry& raw,
                                                   const GroundTruthBaseState& world);

struct GroundTruthSample {
  nav_msgs::msg::Odometry::SharedPtr raw;
  GroundTruthBaseState world;
  bool valid{false};
};

class GroundTruthOdometry {
 public:
  using Message = nav_msgs::msg::Odometry;

  template <typename Node>
  GroundTruthOdometry(Node& node, const std::string& topic, const rclcpp::QoS& qos,
                      GroundTruthTwistConvention convention) : convention_(convention) {
    subscription_ = node.template create_subscription<Message>(
        topic, qos, [this](Message::SharedPtr message) {
          buffer_.writeFromNonRT(std::move(message));
          ready_.store(true, std::memory_order_release);
        });
  }

  bool isReady() const { return ready_.load(std::memory_order_acquire); }

  // Both controller families consume position and velocities in world axes.
  // raw retains the original timestamp and frame metadata for synchronization.
  bool readWorld(GroundTruthSample& output) {
    if (!isReady()) return false;
    const auto* sample = buffer_.readFromRT();
    if (!sample || !*sample) return false;
    GroundTruthSample result;
    result.raw = *sample;
    result.valid = decodeGroundTruthOdometry(*result.raw, convention_, result.world);
    output = std::move(result);
    return true;
  }

 private:
  GroundTruthTwistConvention convention_;
  realtime_tools::RealtimeBuffer<Message::SharedPtr> buffer_;
  std::atomic_bool ready_{false};
  rclcpp::Subscription<Message>::SharedPtr subscription_;
};

}  // namespace legged
