#pragma once

#include "legged_interface/optimization/QPProblem.hpp"

namespace wql {

enum class SolveStatus { Optimal, InvalidInput, Infeasible, IterationLimit, Failed };

struct QPResult {
    SolveStatus status{SolveStatus::Failed};
    VectorX x;
    double equality_residual{};
    double inequality_violation{};
    std::string message;

    [[nodiscard]] explicit operator bool() const noexcept { return status == SolveStatus::Optimal; }
};

class QPSolver {
public:
    virtual ~QPSolver() = default;
    [[nodiscard]] virtual QPResult solve(const QPProblem& problem) const = 0;
};

}  // namespace wql
