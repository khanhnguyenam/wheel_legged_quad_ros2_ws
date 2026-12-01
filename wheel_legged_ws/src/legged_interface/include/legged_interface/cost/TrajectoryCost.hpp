#pragma once

#include "legged_interface/optimization/QPProblem.hpp"
#include "legged_interface/trajectory/PlanarArc.hpp"

namespace wql {

struct TrackingCostEvaluation {
    double value;
    VectorX gradient;
    MatrixX hessian;
};

// For y(x) = nominal + map*x, evaluate 0.5*(y - target)' W (y - target).
[[nodiscard]] TrackingCostEvaluation evaluateTrackingCost(
    const MatrixX& map, const VectorX& nominal, const VectorX& target,
    const VectorX& weights, const VectorX& decision);

void addDiagonalTrackingCost(QPProblem& qp, const MatrixX& map, const VectorX& nominal,
                             const VectorX& target, const VectorX& weights);
void addTrackingCost(QPProblem& qp, const MatrixX& map, const VectorX& nominal,
                     const VectorX& target, double weight);
void addSmoothMotionCost(QPProblem& qp, const AffineSpline& spline, double duration,
                         const Vector3& velocity_target, double smoothness_weight,
                         double velocity_weight, const PlanarArc* turn = nullptr);

}  // namespace wql
