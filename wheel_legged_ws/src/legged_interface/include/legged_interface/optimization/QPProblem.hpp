#pragma once

#include "legged_common/Validation.hpp"

namespace wql {

// Minimize 0.5*x'Q*x + c'x, with Aeq*x=beq and Aineq*x<=bineq.
struct QPProblem {
    MatrixX Q;
    VectorX c;
    MatrixX Aeq;
    VectorX beq;
    MatrixX Aineq;
    VectorX bineq;

    explicit QPProblem(Eigen::Index variables);
    [[nodiscard]] ValidationResult validate() const;
    void addLeastSquares(const MatrixX& A, const VectorX& b);
};

}  // namespace wql
