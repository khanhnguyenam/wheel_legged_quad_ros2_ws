// Defines the five-command joint handle shared by ROS 2 controllers and hardware plugins.

#pragma once

#include <hardware_interface/loaned_command_interface.hpp>

#include "legged_common/hardware_interface/JointCommand.h"

namespace legged {

inline constexpr char kPositionCommandInterface[] = "position";
inline constexpr char kVelocityCommandInterface[] = "velocity";
inline constexpr char kKpCommandInterface[] = "kp";
inline constexpr char kKdCommandInterface[] = "kd";
inline constexpr char kEffortCommandInterface[] = "effort";

class HybridJointHandle {
 public:
  HybridJointHandle(hardware_interface::LoanedCommandInterface& position,
                    hardware_interface::LoanedCommandInterface& velocity,
                    hardware_interface::LoanedCommandInterface& kp,
                    hardware_interface::LoanedCommandInterface& kd,
                    hardware_interface::LoanedCommandInterface& effort)
      : position_(&position), velocity_(&velocity), kp_(&kp), kd_(&kd), effort_(&effort) {}

  void setCommand(double position, double velocity, double kp, double kd, double effort) {
    position_->set_value(position);
    velocity_->set_value(velocity);
    kp_->set_value(kp);
    kd_->set_value(kd);
    effort_->set_value(effort);
  }

  void setCommand(const JointCommand& command) {
    setCommand(command.position, command.velocity, command.kp, command.kd, command.effort);
  }

  void setPositionDesired(double value) { position_->set_value(value); }
  void setVelocityDesired(double value) { velocity_->set_value(value); }
  void setKp(double value) { kp_->set_value(value); }
  void setKd(double value) { kd_->set_value(value); }
  void setFeedforward(double value) { effort_->set_value(value); }

 private:
  hardware_interface::LoanedCommandInterface* position_;
  hardware_interface::LoanedCommandInterface* velocity_;
  hardware_interface::LoanedCommandInterface* kp_;
  hardware_interface::LoanedCommandInterface* kd_;
  hardware_interface::LoanedCommandInterface* effort_;
};

}  // namespace legged
