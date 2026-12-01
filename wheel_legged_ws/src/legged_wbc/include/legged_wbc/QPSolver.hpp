#pragma once

#include "legged_interface/optimization/QPSolver.hpp"

namespace wql {

class QpOasesSolver final : public QPSolver {
public:
    [[nodiscard]] QPResult solve(const QPProblem& problem) const override;
};

}  // namespace wql
