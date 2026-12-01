#pragma once

#include "legged_interface/JointLimits.hpp"
#include "legged_wbc/QPProblem.hpp"

#include <span>

namespace wql {

// q(s) = q + s*dq + (s²/2)*ddq for constant acceleration over a
// short preview. Continuous wheel joints get a speed bound only.
void constrainJointMotion(QPProblem& qp, const MatrixX& acceleration_map,
                          const VectorX& position, const VectorX& speed,
                          std::span<const JointLimits> limits, double preview_s);

}  // namespace wql
