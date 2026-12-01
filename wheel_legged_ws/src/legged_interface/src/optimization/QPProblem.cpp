#include "legged_interface/optimization/QPProblem.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <stdexcept>

namespace wql {

QPProblem::QPProblem(Eigen::Index n)
    : Q(MatrixX::Zero(n, n)), c(VectorX::Zero(n)), Aeq(0, n), beq(0),
      Aineq(0, n), bineq(0) {}

ValidationResult QPProblem::validate() const
{
    const auto n = c.size();
    if (n <= 0 || Q.rows() != n || Q.cols() != n || Aeq.cols() != n
        || Aineq.cols() != n || Aeq.rows() != beq.size()
        || Aineq.rows() != bineq.size() || !Q.allFinite() || !c.allFinite()
        || !Aeq.allFinite() || !beq.allFinite() || !Aineq.allFinite() || !bineq.allFinite()) {
        return ValidationResult::failure("QP dimensions or entries are invalid.");
    }
    if (!Q.isApprox(Q.transpose(), 1e-10)) {
        return ValidationResult::failure("QP Hessian is asymmetric.");
    }
    Eigen::SelfAdjointEigenSolver<MatrixX> eig(Q, Eigen::EigenvaluesOnly);
    if (eig.info() != Eigen::Success || eig.eigenvalues().minCoeff()
        < -1e-10 * std::max(1.0, Q.cwiseAbs().maxCoeff())) {
        return ValidationResult::failure("QP Hessian is not positive semidefinite.");
    }
    return ValidationResult::success();
}

void QPProblem::addLeastSquares(const MatrixX& A, const VectorX& b)
{
    if (A.cols() != c.size() || A.rows() != b.size() || !A.allFinite() || !b.allFinite()) {
        throw std::invalid_argument("Invalid least-squares dimensions or values.");
    }
    Q.noalias() += A.transpose() * A;
    c.noalias() -= A.transpose() * b;
}

}  // namespace wql
