// Provides the shared ros2_control storage, validation, and hybrid joint interfaces for legged hardware backends.

#pragma once

#include <cstddef>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>

namespace legged {

struct HybridJointData {
  double position{0.0};
  double velocity{0.0};
  double effort{0.0};
  double positionDesired{0.0};
  double velocityDesired{0.0};
  double kp{0.0};
  double kd{0.0};
  double feedforward{0.0};
};

class LeggedHW : public hardware_interface::SystemInterface {
 public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

 protected:
  size_t jointIndex(const std::string& name) const;
  double& sensorState(const std::string& component, const std::string& interfaceName);
  void setSafeCommands(double damping = 3.0);

  std::vector<HybridJointData> jointData_;

 private:
  bool validateJoint(const hardware_interface::ComponentInfo& joint) const;

  std::unordered_map<std::string, size_t> jointNameToIndex_;
  std::map<std::string, double> sensorStates_;
};

}  // namespace legged
