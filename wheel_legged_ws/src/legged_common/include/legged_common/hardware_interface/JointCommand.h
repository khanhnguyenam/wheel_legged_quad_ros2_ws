#pragma once

namespace legged {

struct JointCommand {
  double position{};
  double velocity{};
  double kp{};
  double kd{};
  double effort{};
};

// Convert a hybrid joint command to effort at the measured joint state.
inline double jointEffort(const JointCommand& command, double position, double velocity) {
  return command.kp * (command.position - position) +
         command.kd * (command.velocity - velocity) + command.effort;
}

}  // namespace legged
