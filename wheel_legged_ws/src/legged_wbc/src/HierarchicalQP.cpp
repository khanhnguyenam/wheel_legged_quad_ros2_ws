#include "legged_wbc/HierarchicalQPSolver.hpp"

#include <Eigen/SVD>

#include <algorithm>

namespace wql {
namespace {

double infNorm(const VectorX& v)
{
    return v.size() ? v.lpNorm<Eigen::Infinity>() : 0.0;
}

double violation(const VectorX& v)
{
    return v.size() ? std::max(0.0, v.maxCoeff()) : 0.0;
}

}  // namespace

HQPResult HierarchicalQPSolver::solve(
    const QPProblem& hard, std::span<const TrackingTask> levels, bool optional_last_level) const
{
    HQPResult out;
    const auto invalid = [&](SolveStatus status, const std::string& detail) {
        out.solution = {status, {}, 0, 0, detail};
        return out;
    };
    if (const auto check = hard.validate(); !check) {
        return invalid(SolveStatus::InvalidInput, check.message);
    }
    const auto n = hard.c.size();
    if (!hard.Q.isZero(0.0) || !hard.c.isZero(0.0)) {
        return invalid(SolveStatus::InvalidInput, "HQP hard level must contain only constraints.");
    }
    for (const auto& task : levels) {
        if (task.A.cols() != n || task.A.rows() != task.b.size()
            || !task.A.allFinite() || !task.b.allFinite()) {
            return invalid(SolveStatus::InvalidInput, "Invalid HQP tracking task.");
        }
    }

    VectorX x = VectorX::Zero(n);
    MatrixX Z = MatrixX::Identity(n, n);
    if (hard.Aeq.rows()) {
        Eigen::JacobiSVD<MatrixX> eq(hard.Aeq, Eigen::ComputeThinU | Eigen::ComputeFullV);
        eq.setThreshold(1e-10);
        x = eq.solve(hard.beq);
        Z = eq.matrixV().rightCols(n - eq.rank());
        if (infNorm(hard.Aeq * x - hard.beq) > 1e-7) {
            return invalid(SolveStatus::Infeasible, "Inconsistent hard equalities.");
        }
    }

    std::vector<VectorX> achieved;
    std::string refinement_warning;
    // The first QP checks hard feasibility and chooses a point to start the cascade.
    for (std::size_t step = 0; step <= levels.size(); ++step) {
        const TrackingTask* task = step ? &levels[step - 1] : nullptr;
        if (Z.cols()) {
            QPProblem reduced(Z.cols());
            reduced.Aineq = hard.Aineq * Z;
            reduced.bineq = hard.bineq - hard.Aineq * x;
            if (task && task->A.rows()) {
                reduced.addLeastSquares(task->A * Z, task->b - task->A * x);
            } else {
                reduced.Q.setIdentity();
            }

            reduced.Q.diagonal().array() += 1e-10;
            const auto solution = solver_.solve(reduced);
            if (!solution) {
                if (optional_last_level && step == levels.size() && step > 1
                    && solution.status != SolveStatus::InvalidInput) {
                    // x already meets the hard rows and the preceding tracking
                    // tasks. A failed refinement leaves that command intact.
                    refinement_warning = "HQP retained higher priorities after final refinement: " + solution.message;
                    break;
                }
                return invalid(solution.status, "HQP level " + std::to_string(step + 1)
                    + ": " + solution.message);
            }
            x += Z * solution.x;
        }
        if (!x.allFinite() || infNorm(hard.Aeq * x - hard.beq) > 1e-6
            || violation(hard.Aineq * x - hard.bineq) > 1e-6) {
            return invalid(step == 0 ? SolveStatus::Infeasible : SolveStatus::Failed,
                           "HQP hard-priority residual exceeded tolerance.");
        }
        if (task) {
            achieved.push_back(task->A * x);
            if (task->A.rows() && Z.cols() && step < levels.size()) {
                Eigen::JacobiSVD<MatrixX> svd(task->A * Z, Eigen::ComputeFullV);
                svd.setThreshold(1e-9);
                Z = (Z * svd.matrixV().rightCols(Z.cols() - svd.rank())).eval();
            }
        }
    }
    for (std::size_t i = 0; i < levels.size(); ++i) {
        const VectorX final = levels[i].A * x;
        if (i < achieved.size() && infNorm(final - achieved[i]) > 1e-6) {
            return invalid(SolveStatus::Failed, "A lower HQP level changed an achieved higher task.");
        }
        out.level_residuals.push_back((final - levels[i].b).norm());
    }
    out.solution = {SolveStatus::Optimal, x, infNorm(hard.Aeq * x - hard.beq),
                    violation(hard.Aineq * x - hard.bineq), refinement_warning};
    return out;
}

}  // namespace wql
