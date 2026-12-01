#pragma once

#include "legged_interface/optimization/QPProblem.hpp"

namespace wql {

void constrainContactAcceleration(QPProblem& qp, Eigen::Index offset, double friction);

}  // namespace wql
