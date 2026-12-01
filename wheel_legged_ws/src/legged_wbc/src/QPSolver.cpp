#include "legged_wbc/QPSolver.hpp"

#include <qpOASES.hpp>

#include <algorithm>
#include <mutex>

namespace wql {

QPResult QpOasesSolver::solve(const QPProblem& p) const
{
    const auto valid = p.validate();
    if (!valid) {
        return {SolveStatus::InvalidInput, {}, 0, 0, valid.message};
    }
    using RowMatrix = Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
    using QpVector = Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, 1>;
    const auto eq = p.beq.size();
    const auto ineq = p.bineq.size();
    RowMatrix H = p.Q.template cast<qpOASES::real_t>();
    RowMatrix A(eq + ineq, p.c.size());
    A.topRows(eq) = p.Aeq;
    A.bottomRows(ineq) = p.Aineq;
    QpVector lower(eq + ineq), upper(eq + ineq);
    lower.head(eq) = p.beq;
    lower.tail(ineq).setConstant(-qpOASES::INFTY);
    upper.head(eq) = p.beq;
    upper.tail(ineq) = p.bineq;
    const QpVector gradient = p.c;
    // qpOASES shares its diagnostic handler across QProblem instances.
    // Serialize individual solves when the planner and WBC run concurrently.
    static std::mutex qp_oases_mutex;
    const std::lock_guard lock(qp_oases_mutex);
    qpOASES::QProblem solver(p.c.size(), eq + ineq);
    qpOASES::Options options;
    options.setToMPC();
    options.printLevel = qpOASES::PL_NONE;
    options.enableEqualities = qpOASES::BT_TRUE;
    options.enableRegularisation = qpOASES::BT_TRUE;
    options.numRegularisationSteps = 5;
    options.ensureConsistency();
    solver.setOptions(options);
    qpOASES::int_t iterations = 500;
    const auto rc = solver.init(H.data(), gradient.data(), A.data(),
                                nullptr, nullptr, lower.data(), upper.data(), iterations);
    if (rc != qpOASES::SUCCESSFUL_RETURN) {
        const auto status = solver.isInfeasible() == qpOASES::BT_TRUE
            || rc == qpOASES::RET_INIT_FAILED_INFEASIBILITY
            ? SolveStatus::Infeasible
            : rc == qpOASES::RET_MAX_NWSR_REACHED ? SolveStatus::IterationLimit : SolveStatus::Failed;
        return {status, {}, 0, 0, "qpOASES status " + std::to_string(static_cast<int>(rc))};
    }
    QpVector x(p.c.size());
    if (solver.getPrimalSolution(x.data()) != qpOASES::SUCCESSFUL_RETURN || !x.allFinite()) {
        return {SolveStatus::Failed, {}, 0, 0, "Invalid qpOASES solution."};
    }
    const double re = eq ? (p.Aeq * x - p.beq).lpNorm<Eigen::Infinity>() : 0.0;
    const double ri = ineq ? std::max(0.0, (p.Aineq * x - p.bineq).maxCoeff()) : 0.0;
    if (std::max(re, ri) > 1e-6) {
        return {SolveStatus::Failed, {}, re, ri, "QP primal feasibility check failed."};
    }
    return {SolveStatus::Optimal, x, re, ri, {}};
}

}  // namespace wql
