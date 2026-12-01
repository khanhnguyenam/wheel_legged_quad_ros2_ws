#include "legged_interface/cost/BaseTrajectoryCost.hpp"

#include <cmath>

namespace wql {

bool valid(const BaseTrajectoryWeights& weights)
{
    return std::isfinite(weights.acceleration) && weights.acceleration > 0.0
        && std::isfinite(weights.velocity) && weights.velocity > 0.0
        && std::isfinite(weights.displacement) && weights.displacement > 0.0;
}

void addBaseMotionCost(QPProblem& qp, const AffineSpline& spline, double duration,
                       const Vector3& displacement, const BaseTrajectoryWeights& weights, const PlanarArc* turn)
{
    addSmoothMotionCost(qp, spline, duration, displacement / duration, weights.acceleration, weights.velocity, turn);
    Vector3 endpoint = displacement;
    if (turn) {
        endpoint -= turn->baseOffset(duration).p;
    }
    addTrackingCost(qp, MatrixX::Identity(2, 2), VectorX::Zero(2), endpoint.head<2>(), weights.displacement);
}

}  // namespace wql
