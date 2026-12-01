#pragma once

#include "legged_interface/cost/TrajectoryCost.hpp"

namespace wql {

struct WheelTrajectoryWeights {
    double rolling_acceleration{.003};
    double rolling_velocity{3.};
    double rolling_travel{45.};
    double swing_acceleration{.006};
    double touchdown_longitudinal{320.};
    double touchdown_lateral{600.};
    double swing_clearance{600.};
};

[[nodiscard]] bool valid(const WheelTrajectoryWeights& weights);

void addRollingCost(QPProblem& qp, const AffineSpline& spline, double duration,
                    const Vector3& direction, double speed, const WheelTrajectoryWeights& weights);
void addSwingTargetCost(QPProblem& qp, const Eigen::Vector2d& travel_m, double height_m,
                        const WheelTrajectoryWeights& weights);
void addSwingSmoothnessCost(QPProblem& qp, const AffineSpline& spline, double duration,
                           const WheelTrajectoryWeights& weights);

}  // namespace wql
