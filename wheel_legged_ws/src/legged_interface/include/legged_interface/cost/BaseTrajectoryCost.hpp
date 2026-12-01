#pragma once

#include "legged_interface/cost/TrajectoryCost.hpp"

namespace wql {

struct BaseTrajectoryWeights {
    double acceleration{.04};
    double velocity{1.5};
    double displacement{25.};
};

[[nodiscard]] bool valid(const BaseTrajectoryWeights& weights);

void addBaseMotionCost(QPProblem& qp, const AffineSpline& spline, double duration,
                       const Vector3& displacement, const BaseTrajectoryWeights& weights,
                       const PlanarArc* turn = nullptr);

}  // namespace wql
