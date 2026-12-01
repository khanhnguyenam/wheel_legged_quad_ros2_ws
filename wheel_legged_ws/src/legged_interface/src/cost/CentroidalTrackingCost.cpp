#include "legged_interface/cost/CentroidalTrackingCost.hpp"

#include "legged_interface/cost/TrajectoryCost.hpp"

namespace wql {

void addCentroidalTracking(QPProblem& qp, const MatrixX& state_jacobian, const VectorX& initial_state,
                            const CentroidalKnot& goal, bool terminal)
{
    VectorX target = VectorX::Zero(12);
    target.segment<3>(0) = goal.com_target.p;
    target.segment<3>(3) = goal.com_target.v;
    // State order is CoM [m], velocity [m/s], attitude error [rad],
    // angular velocity [rad/s]. The terminal knot carries double weight.
    VectorX weights(12);
    weights << 18., 45., 100., 9., 13., 18., 35., 35., 8., 4., 4., 2.;
    const double scale = terminal ? 2.0 : 1.0;
    addDiagonalTrackingCost(qp, state_jacobian, initial_state, target, scale * goal.duration_s * weights);
}

}  // namespace wql
