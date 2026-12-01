#pragma once

#include "legged_interface/constraint/TrajectoryConstraints.hpp"

namespace wql {

void constrainRollingTravel(QPProblem& qp, double duration, double speed);
void constrainSwingTarget(QPProblem& qp, double min_clearance_m, double lateral_limit_m);
void constrainSwingWorkspace(QPProblem& qp, const AffinePoint& point,
                             const Vector3& lift_off, double touchdown_z);

}  // namespace wql
