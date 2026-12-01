#pragma once

#include "legged_wbc/QPSolver.hpp"

#include <span>
#include <vector>

namespace wql {

struct TrackingTask {
    MatrixX A;
    VectorX b;
};

struct HQPResult {
    QPResult solution;
    std::vector<double> level_residuals;
};

// Hard feasibility at priority one. Each following level minimizes a
// least-squares task in the null space of the achieved higher priorities.
class HierarchicalQPSolver {
public:
    explicit HierarchicalQPSolver(const QPSolver& solver) : solver_(solver) {}
    [[nodiscard]] HQPResult solve(
        const QPProblem& constraints, std::span<const TrackingTask> levels, bool optional_last_level = false) const;

private:
    const QPSolver& solver_;
};

}  // namespace wql
