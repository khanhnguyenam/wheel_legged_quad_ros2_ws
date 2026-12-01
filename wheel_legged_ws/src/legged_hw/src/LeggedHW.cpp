// Implements common ros2_control interface validation and stable data storage for legged hardware systems.

#include "legged_hw/LeggedHW.h"

#include <algorithm>
#include <array>
#include <limits>
#include <stdexcept>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/logging.hpp>

#include <legged_common/hardware_interface/ContactSensorInterface.h>
#include <legged_common/hardware_interface/HybridJointInterface.h>

namespace legged {
namespace {

// Checking ".state_interfaces" or ".command_interface" base-on the joint name
bool hasInterface(const std::vector<hardware_interface::InterfaceInfo>& interfaces, const std::string& name) {
  return std::any_of(interfaces.begin(), interfaces.end(), [&name](const auto& interface) { return interface.name == name; });
}

std::string sensorKey(const std::string& component, const std::string& interfaceName) {
  return component + "/" + interfaceName;
}

}  // namespace

LeggedHW::CallbackReturn LeggedHW::on_init(const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    RCLCPP_ERROR(rclcpp::get_logger("LeggedHW"), "Hardware Interface failed to start in ros2_control");
    return CallbackReturn::ERROR;
  }
  if (info_.joints.empty()) {
    RCLCPP_ERROR(rclcpp::get_logger("LeggedHW"), "No joints are declared in ros2_control");
    return CallbackReturn::ERROR;
  }

  jointData_.assign(info_.joints.size(), HybridJointData{});
  jointNameToIndex_.clear();
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    if (!validateJoint(info_.joints[i]) || !jointNameToIndex_.emplace(info_.joints[i].name, i).second) {
      RCLCPP_ERROR(rclcpp::get_logger("LeggedHW"), "Invalid or duplicate joint '%s'", info_.joints[i].name.c_str());
      return CallbackReturn::ERROR;
    }
  }

  sensorStates_.clear();
  for (const auto& sensor : info_.sensors) {
    for (const auto& interface : sensor.state_interfaces) {
      sensorStates_.emplace(sensorKey(sensor.name, interface.name), 0.0);
    }
  }
  const auto quaternionW = sensorStates_.find(sensorKey("base_imu", "orientation.w"));
  if (quaternionW != sensorStates_.end()) {
    quaternionW->second = 1.0;
  }
  return CallbackReturn::SUCCESS;
}

//expose data areas where controller takes states
std::vector<hardware_interface::StateInterface> LeggedHW::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(info_.joints.size() * 3 + sensorStates_.size());
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto& joint = info_.joints[i];
    for (const auto& interface : joint.state_interfaces) {
      if (interface.name == hardware_interface::HW_IF_POSITION) {
        interfaces.emplace_back(joint.name, interface.name, &jointData_[i].position);
      } else if (interface.name == hardware_interface::HW_IF_VELOCITY) {
        interfaces.emplace_back(joint.name, interface.name, &jointData_[i].velocity);
      } else if (interface.name == hardware_interface::HW_IF_EFFORT) {
        interfaces.emplace_back(joint.name, interface.name, &jointData_[i].effort);
      }
    }
  }
  for (const auto& sensor : info_.sensors) {
    for (const auto& interface : sensor.state_interfaces) {
      interfaces.emplace_back(sensor.name, interface.name, &sensorState(sensor.name, interface.name));
    }
  }
  return interfaces;
}

//expose data areas where controller send command to motor controller
std::vector<hardware_interface::CommandInterface> LeggedHW::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(info_.joints.size() * 5);
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto& joint = info_.joints[i];
    for (const auto& interface : joint.command_interfaces) {
      if (interface.name == kPositionCommandInterface) {
        interfaces.emplace_back(joint.name, interface.name, &jointData_[i].positionDesired);
      } else if (interface.name == kVelocityCommandInterface) {
        interfaces.emplace_back(joint.name, interface.name, &jointData_[i].velocityDesired);
      } else if (interface.name == kKpCommandInterface) {
        interfaces.emplace_back(joint.name, interface.name, &jointData_[i].kp);
      } else if (interface.name == kKdCommandInterface) {
        interfaces.emplace_back(joint.name, interface.name, &jointData_[i].kd);
      } else if (interface.name == kEffortCommandInterface) {
        interfaces.emplace_back(joint.name, interface.name, &jointData_[i].feedforward);
      }
    }
  }
  return interfaces;
}

size_t LeggedHW::jointIndex(const std::string& name) const {
  const auto iterator = jointNameToIndex_.find(name);
  if (iterator == jointNameToIndex_.end()) {
    throw std::out_of_range("Unknown leg joint: " + name);
  }
  return iterator->second;
}

double& LeggedHW::sensorState(const std::string& component, const std::string& interfaceName) {
  const auto iterator = sensorStates_.find(sensorKey(component, interfaceName));
  if (iterator == sensorStates_.end()) {
    throw std::out_of_range("Unknown sensor interface: " + sensorKey(component, interfaceName));
  }
  return iterator->second;
}

void LeggedHW::setSafeCommands(double damping) {
  for (auto& joint : jointData_) {
    joint.positionDesired = joint.position;
    joint.velocityDesired = 0.0;
    joint.kp = 0.0;
    joint.kd = damping;
    joint.feedforward = 0.0;
  }
}

bool LeggedHW::validateJoint(const hardware_interface::ComponentInfo& joint) const {
  const std::array<std::string, 3> requiredStates = {
      hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT};
  const std::array<std::string, 5> requiredCommands = {
      kPositionCommandInterface, kVelocityCommandInterface, kKpCommandInterface, kKdCommandInterface,
      kEffortCommandInterface};
  return std::all_of(requiredStates.begin(), requiredStates.end(), [&joint](const auto& name) {
           return hasInterface(joint.state_interfaces, name);
         }) &&
         std::all_of(requiredCommands.begin(), requiredCommands.end(), [&joint](const auto& name) {
           return hasInterface(joint.command_interfaces, name);
         });
}

}  // namespace legged
