#pragma once

#include "legged_interface/WheelLeggedInterface.hpp"

namespace wql {

[[nodiscard]] QPResult optimizeRollingWheel(const QPSolver& solver, const Vector3& start, const Vector3& direction,
                           double duration, double velocity, WheelTrajectory& trajectory,
                           const WheelTrajectoryWeights& weights = {});

[[nodiscard]] QPResult optimizeSwingWheel(const QPSolver& solver, const Vector3& start, const Vector3& end_nominal,
                         const Vector3& forward, double duration, const Eigen::Vector2d& desired_step,
                         double lateral_limit_m, double apex_hold_s,
                         const LocomotionParameters& params, WheelTrajectory& trajectory);

}  // namespace wql
