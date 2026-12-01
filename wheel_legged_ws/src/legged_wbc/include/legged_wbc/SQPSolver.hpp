#pragma once

#include "legged_wbc/QPSolver.hpp"

namespace wql {

// Contract for the later Base TO adapter. Rows use the same sign convention as QPProblem.
struct NLPLinearization {
    double objective{};
    VectorX gradient;
    MatrixX hessian;
    VectorX equality;
    MatrixX equality_jacobian;
    VectorX inequality;
    MatrixX inequality_jacobian;
};

class NonlinearProblem {
public:
    virtual ~NonlinearProblem() = default;
    [[nodiscard]] virtual NLPLinearization linearize(const VectorX& x) const = 0;
};

struct SQPResult {
    QPResult solution;
    unsigned iterations{};
};

class SQPSolver {
public:
    virtual ~SQPSolver() = default;
    [[nodiscard]] virtual SQPResult solve(
        const NonlinearProblem& problem, const VectorX& initial) const = 0;
};

}  // namespace wql
