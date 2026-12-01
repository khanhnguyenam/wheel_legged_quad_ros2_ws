#include "legged_interface/constraint/CentroidalContactConstraint.hpp"

#include "legged_interface/constraint/FrictionCone.hpp"

namespace wql {

void constrainContactAcceleration(QPProblem& qp, Eigen::Index offset, double friction)
{
    // Each decision is force divided by mass. For absent contacts there is
    // no decision; a flight interval has exactly zero ground reaction force.
    const auto cone = buildFrictionCone(Matrix3::Identity(), friction);
    const auto rows = qp.bineq.size();
    qp.Aineq.conservativeResize(rows + 6, Eigen::NoChange);
    qp.Aineq.bottomRows(6).setZero();
    qp.Aineq.block<5, 3>(rows, offset) = cone.jacobian_W;
    qp.Aineq(rows + 5, offset + 2) = 1.0;
    qp.bineq.conservativeResize(rows + 6);
    qp.bineq.segment<5>(rows) = cone.upper_bound;
    // Limit the single-wheel vertical force divided by robot mass.
    qp.bineq(rows + 5) = 18.0;
}

}  // namespace wql
