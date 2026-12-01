// Implements the Gazebo Sim ros2_control backend for hybrid joints, IMU, contacts, and command delay.

#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gz_ros2_control/gz_system_interface.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

namespace legged {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class LeggedHWSimPrivate;

class LeggedHWSim final : public gz_ros2_control::GazeboSimSystemInterface {
 public:
  LeggedHWSim();
  ~LeggedHWSim() override;

  CallbackReturn on_init(const hardware_interface::HardwareInfo& systemInfo) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previousState) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previousState) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previousState) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;

  bool initSim(rclcpp::Node::SharedPtr& modelNode,
               std::map<std::string, sim::Entity>& joints,
               const hardware_interface::HardwareInfo& hardwareInfo,
               sim::EntityComponentManager& ecm,
               int& updateRate) override;

 private:
  std::unique_ptr<LeggedHWSimPrivate> data_;
};

}  // namespace legged
