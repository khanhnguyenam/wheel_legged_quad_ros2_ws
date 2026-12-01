#pragma once

#include "legged_interface/trajectory/CentroidalMpc.hpp"

namespace wql {

void addCentroidalTracking(QPProblem& qp, const MatrixX& state_jacobian, const VectorX& initial_state,
                            const CentroidalKnot& goal, bool terminal);

}  // namespace wql
