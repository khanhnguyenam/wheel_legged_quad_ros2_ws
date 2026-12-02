#pragma once

#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace legged {
// The configured names are required to be unique and have a matching limits array.
inline bool mapEffortCommand(const sensor_msgs::msg::JointState& msg,
                             const std::vector<std::string>& joints,
                             const std::vector<double>& limits,
                             std::vector<double>& mapped) {
  if (msg.name.size() != joints.size() || msg.effort.size() != joints.size() ||
      limits.size() != joints.size() || msg.header.stamp.sec < 0 ||
      msg.header.stamp.nanosec >= 1000000000) return false;
  std::vector<double> result(joints.size());
  for (std::size_t i = 0; i < joints.size(); ++i) {
    const auto it = std::find(msg.name.begin(), msg.name.end(), joints[i]);
    if (it == msg.name.end()) return false;
    const auto index = static_cast<std::size_t>(it - msg.name.begin());
    if (!std::isfinite(msg.effort[index]) || std::abs(msg.effort[index]) > limits[i] + 1e-6) return false;
    result[i] = msg.effort[index];
  }
  mapped = std::move(result);
  return true;
}
}  // namespace legged
