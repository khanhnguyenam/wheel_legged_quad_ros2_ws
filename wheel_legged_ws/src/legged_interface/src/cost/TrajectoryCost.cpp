#include "legged_interface/cost/TrajectoryCost.hpp"

#include <cmath>
#include <stdexcept>

namespace wql {

namespace {

struct WeightedResidual {
    MatrixX jacobian;
    VectorX at_origin;
};

WeightedResidual trackingResidual(const MatrixX& map, const VectorX& nominal,
                                  const VectorX& target, const VectorX& weights)
{
    if (map.rows() != nominal.size() || map.rows() != target.size() || map.rows() != weights.size()
        || !map.allFinite() || !nominal.allFinite() || !target.allFinite()
        || !weights.allFinite() || (weights.array() < 0.0).any()) {
        throw std::invalid_argument("Invalid tracking residual dimensions or weights.");
    }
    // Scale the residual once. Its QP Hessian is JᵀJ, so nonnegative
    // weights keep the resulting problem positive semidefinite.
    const VectorX scales = weights.array().sqrt();
    return {scales.asDiagonal() * map, scales.asDiagonal() * (nominal - target)};
}

}  // namespace

TrackingCostEvaluation evaluateTrackingCost(const MatrixX& map, const VectorX& nominal,
                                              const VectorX& target, const VectorX& weights,
                                              const VectorX& decision)
{
    if (map.cols() != decision.size() || !decision.allFinite()) {
        throw std::invalid_argument("Invalid tracking decision.");
    }
    const auto model = trackingResidual(map, nominal, target, weights);
    const VectorX residual = model.at_origin + model.jacobian * decision;
    return {0.5 * residual.squaredNorm(), model.jacobian.transpose() * residual,
            model.jacobian.transpose() * model.jacobian};
}

void addDiagonalTrackingCost(QPProblem& qp, const MatrixX& map, const VectorX& nominal,
                             const VectorX& target, const VectorX& weights)
{
    const auto model = trackingResidual(map, nominal, target, weights);
    qp.addLeastSquares(model.jacobian, -model.at_origin);
}

void addTrackingCost(QPProblem& qp, const MatrixX& map, const VectorX& nominal,
                     const VectorX& target, double weight)
{
    addDiagonalTrackingCost(qp, map, nominal, target, VectorX::Constant(map.rows(), weight));
}

void addSmoothMotionCost(QPProblem& qp, const AffineSpline& spline, double duration,
                         const Vector3& velocity_target, double smoothness_weight,
                         double velocity_weight, const PlanarArc* turn)
{
    // Gauss-Legendre is exact for the polynomial terms and approximates the arc integrals.
    constexpr std::array nodes{-0.906179845938664, -0.538469310105683, 0.0,
                               0.538469310105683, 0.906179845938664};
    constexpr std::array weights{0.236926885056189, 0.478628670499366, 0.568888888888889,
                                 0.478628670499366, 0.236926885056189};
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        const double step = weights[i] * duration / 2.0;
        const double time = (nodes[i] + 1.0) * duration / 2.0;
        auto sample = spline.sample(time);
        Vector3 target = velocity_target;
        if (turn) {
            const auto correction = turn->baseOffset(time);
            sample.nominal.v += correction.v;
            sample.nominal.a += correction.a;
            if (turn->continuous()) {
                target = correction.v;
            }
        }
        addTrackingCost(qp, sample.acceleration, sample.nominal.a, Vector3::Zero(),
                        step * smoothness_weight);
        addTrackingCost(qp, sample.velocity, sample.nominal.v, target,
                        step * velocity_weight);
    }
}

}  // namespace wql
