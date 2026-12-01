#pragma once

#include "legged_interface/WheelLeggedInterface.hpp"

namespace wql {

[[nodiscard]] QPResult optimizeBaseTrajectory(const QPSolver& solver, const LocomotionState& state, const GaitSchedule& gait,
                   const std::array<WheelTrajectory, kLegCount>& wheels, const Vector3& displacement,
                   const LocomotionParameters& params, QuinticSpline& trajectory,
                   const std::optional<PlanarArc>& turn);

}  // namespace wql
