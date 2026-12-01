#include "legged_interface/cost/WheelTrajectoryCost.hpp"

#include <algorithm>
#include <cmath>

namespace wql {

bool valid(const WheelTrajectoryWeights& weights)
{
    const std::array values{weights.rolling_acceleration, weights.rolling_velocity,
        weights.rolling_travel, weights.swing_acceleration, weights.touchdown_longitudinal,
        weights.touchdown_lateral, weights.swing_clearance};
    return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v) && v > 0.0; });
}

void addRollingCost(QPProblem& qp, const AffineSpline& spline, double duration,
                    const Vector3& direction, double speed, const WheelTrajectoryWeights& weights)
{
    addSmoothMotionCost(qp, spline, duration, speed * direction, weights.rolling_acceleration, weights.rolling_velocity);
    addTrackingCost(qp, MatrixX::Identity(1, 1), VectorX::Zero(1),
                    VectorX::Constant(1, speed * duration), weights.rolling_travel);
}

void addSwingTargetCost(QPProblem& qp, const Eigen::Vector2d& travel_m, double height_m,
                        const WheelTrajectoryWeights& weights)
{
    const Vector3 target{std::clamp(travel_m.x(), -0.09, 0.09), travel_m.y(), height_m};
    // Touchdown along the commanded heading, lateral placement and clearance.
    const Vector3 diagonal{weights.touchdown_longitudinal, weights.touchdown_lateral, weights.swing_clearance};
    addDiagonalTrackingCost(qp, Matrix3::Identity(), Vector3::Zero(), target, diagonal);
}

void addSwingSmoothnessCost(QPProblem& qp, const AffineSpline& spline, double duration,
                           const WheelTrajectoryWeights& weights)
{
    addSmoothMotionCost(qp, spline, duration, Vector3::Zero(), weights.swing_acceleration, 0.0);
}

}  // namespace wql
