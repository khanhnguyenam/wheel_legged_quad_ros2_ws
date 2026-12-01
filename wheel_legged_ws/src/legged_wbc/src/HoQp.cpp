//
// Created by qiayuan on 2022/6/28.
//
// Ref: https://github.com/bernhardpg/quadruped_locomotion
//

#include "legged_wbc/HoQp.h"

#include <qpOASES.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace legged {

HoQp::HoQp(Task task, HoQp::HoQpPtr higherProblem) : task_(std::move(task)), higherProblem_(std::move(higherProblem)) {
  initVars();
  formulateProblem();
  solveProblem();
  // For next problem
  buildZMatrix();
  stackSlackSolutions();
}

void HoQp::initVars() {
  // Task variables
  numSlackVars_ = task_.d_.rows();
  hasEqConstraints_ = task_.a_.rows() > 0;
  hasIneqConstraints_ = numSlackVars_ > 0;

  // Pre-Task variables
  if (higherProblem_ != nullptr) {
    stackedZPrev_ = higherProblem_->getStackedZMatrix();
    stackedTasksPrev_ = higherProblem_->getStackedTasks();
    stackedSlackSolutionsPrev_ = higherProblem_->getStackedSlackSolutions();
    xPrev_ = higherProblem_->getSolutions();
    numPrevSlackVars_ = higherProblem_->getSlackedNumVars();

    numDecisionVars_ = stackedZPrev_.cols();
  } else {
    numDecisionVars_ = std::max(task_.a_.cols(), task_.d_.cols());

    stackedTasksPrev_ = Task(numDecisionVars_);
    stackedZPrev_ = matrix_t::Identity(numDecisionVars_, numDecisionVars_);
    stackedSlackSolutionsPrev_ = Eigen::VectorXd::Zero(0);
    xPrev_ = Eigen::VectorXd::Zero(numDecisionVars_);
    numPrevSlackVars_ = 0;
  }

  stackedTasks_ = task_ + stackedTasksPrev_;

  // Init convenience matrices
  eyeNvNv_ = matrix_t::Identity(numSlackVars_, numSlackVars_);
  zeroNvNx_ = matrix_t::Zero(numSlackVars_, numDecisionVars_);
}

void HoQp::formulateProblem() {
  buildHMatrix();
  buildCVector();
  buildDMatrix();
  buildFVector();
}

void HoQp::buildHMatrix() {
  matrix_t zTaTaz(numDecisionVars_, numDecisionVars_);

  if (hasEqConstraints_) {
    // Make sure that all eigenvalues of A_t_A are non-negative, which could arise due to numerical issues
    matrix_t aCurrZPrev = task_.a_ * stackedZPrev_;
    zTaTaz = aCurrZPrev.transpose() * aCurrZPrev + 1e-8 * matrix_t::Identity(numDecisionVars_, numDecisionVars_);
    // This way of splitting up the multiplication is about twice as fast as multiplying 4 matrices
  } else {
    zTaTaz.setZero();
  }

  h_ = (matrix_t(numDecisionVars_ + numSlackVars_, numDecisionVars_ + numSlackVars_)  // clang-format off
            << zTaTaz, zeroNvNx_.transpose(),
                zeroNvNx_, eyeNvNv_)  // clang-format on
           .finished();
}

void HoQp::buildCVector() {
  vector_t c = vector_t::Zero(numDecisionVars_ + numSlackVars_);
  vector_t zeroVec = vector_t::Zero(numSlackVars_);

  vector_t temp(numDecisionVars_);
  if (hasEqConstraints_) {
    temp = (task_.a_ * stackedZPrev_).transpose() * (task_.a_ * xPrev_ - task_.b_);
  } else {
    temp.setZero();
  }

  c_ = (vector_t(numDecisionVars_ + numSlackVars_) << temp, zeroVec).finished();
}

void HoQp::buildDMatrix() {
  matrix_t stackedZero = matrix_t::Zero(numPrevSlackVars_, numSlackVars_);

  matrix_t dCurrZ;
  if (hasIneqConstraints_) {
    dCurrZ = task_.d_ * stackedZPrev_;
  } else {
    dCurrZ = matrix_t::Zero(0, numDecisionVars_);
  }

  // NOTE: This is upside down compared to the paper,
  // but more consistent with the rest of the algorithm
  d_ = (matrix_t(2 * numSlackVars_ + numPrevSlackVars_, numDecisionVars_ + numSlackVars_)  // clang-format off
            << zeroNvNx_, -eyeNvNv_,
                stackedTasksPrev_.d_ * stackedZPrev_, stackedZero,
                dCurrZ, -eyeNvNv_)  // clang-format on
           .finished();
}

void HoQp::buildFVector() {
  vector_t zeroVec = vector_t::Zero(numSlackVars_);

  vector_t fMinusDXPrev;
  if (hasIneqConstraints_) {
    fMinusDXPrev = task_.f_ - task_.d_ * xPrev_;
  } else {
    fMinusDXPrev = vector_t::Zero(0);
  }

  const vector_t previousActivity = stackedTasksPrev_.d_ * xPrev_;
  vector_t previousLevelBounds = stackedTasksPrev_.f_ - previousActivity + stackedSlackSolutionsPrev_;
  for (Eigen::Index i = 0; i < previousLevelBounds.size(); ++i) {
    const scalar_t scale = 1.0 + std::abs(stackedTasksPrev_.f_(i)) +
                           std::abs(previousActivity(i)) +
                           std::abs(stackedSlackSolutionsPrev_(i));
    // y = 0 represents the accepted higher-priority solution. Guarantee that
    // it remains feasible despite the primal residual returned by qpOASES.
    previousLevelBounds(i) = std::max(previousLevelBounds(i), 1e-7 * scale);
  }

  f_ = (vector_t(2 * numSlackVars_ + numPrevSlackVars_) << zeroVec,
        previousLevelBounds, fMinusDXPrev)
           .finished();
}

void HoQp::buildZMatrix() {
  if (hasEqConstraints_) {
    assert((task_.a_.cols() > 0));
    const matrix_t projectedTask = task_.a_ * stackedZPrev_;
    auto decomposition = projectedTask.fullPivLu();
    decomposition.setThreshold(1e-7);
    stackedZ_ = stackedZPrev_ * decomposition.kernel();
  } else {
    stackedZ_ = stackedZPrev_;
  }
}

void HoQp::solveProblem() {
  if (!h_.allFinite() || !c_.allFinite() || !d_.allFinite() || !f_.allFinite()) {
    throw std::runtime_error("HoQp contains non-finite QP data");
  }
  auto qpProblem = qpOASES::QProblem(numDecisionVars_ + numSlackVars_, f_.size());
  qpOASES::Options options;
  options.setToMPC();
  options.printLevel = qpOASES::PL_LOW;
  options.enableRegularisation = qpOASES::BT_TRUE;
  options.numRegularisationSteps = 5;
  options.ensureConsistency();
  qpProblem.setOptions(options);
  int nWsr = 1000;

  const auto initStatus = qpProblem.init(h_.data(), c_.data(), d_.data(), nullptr, nullptr, nullptr, f_.data(), nWsr);
  if(initStatus != qpOASES::SUCCESSFUL_RETURN) {
    throw std::runtime_error("HoQp initialization failed, status=" +
        std::to_string(static_cast<int>(initStatus)));
  }
  
  vector_t qpSol(numDecisionVars_ + numSlackVars_);
  const auto solutionStatus = qpProblem.getPrimalSolution(qpSol.data());

  if (solutionStatus != qpOASES::SUCCESSFUL_RETURN || !qpSol.allFinite())
  {
    throw std::runtime_error("HoQp solution extraction failed, status=" +
        std::to_string(static_cast<int>(solutionStatus)));
  }
  

  decisionVarsSolutions_ = qpSol.head(numDecisionVars_);
  slackVarsSolutions_ = qpSol.tail(numSlackVars_);
}

void HoQp::stackSlackSolutions() {
  if (higherProblem_ != nullptr) {
    stackedSlackVars_ = Task::concatenateVectors(higherProblem_->getStackedSlackSolutions(), slackVarsSolutions_);
  } else {
    stackedSlackVars_ = slackVarsSolutions_;
  }
}

}  // namespace legged
