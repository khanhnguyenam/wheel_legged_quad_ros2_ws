//
// Created by qiayuan on 22-12-23.
//

#include "legged_wbc/WeightedWbc.h"

#include <stdexcept>

#include <qpOASES.hpp>

namespace legged {

vector_t WeightedWbc::update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode,
                             scalar_t period) {
  WbcBase::update(stateDesired, inputDesired, rbdStateMeasured, mode, period);

  // Constraints
  Task constraints = formulateConstraints();
  size_t numConstraints = constraints.b_.size() + constraints.f_.size();

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> A(numConstraints, getNumDecisionVars());
  vector_t lbA(numConstraints), ubA(numConstraints);  // clang-format off
  A << constraints.a_,
       constraints.d_;

  lbA << constraints.b_,
         -qpOASES::INFTY * vector_t::Ones(constraints.f_.size());
  ubA << constraints.b_,
         constraints.f_;  // clang-format on

  // Cost
  Task weighedTask = formulateWeightedTasks(stateDesired, inputDesired, period);
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> H = weighedTask.a_.transpose() * weighedTask.a_;
  H.diagonal().array() += 1e-8;
  vector_t g = -weighedTask.a_.transpose() * weighedTask.b_;

  // Solve
  auto qpProblem = qpOASES::QProblem(getNumDecisionVars(), numConstraints);
  qpOASES::Options options;
  options.setToMPC();
  options.printLevel = qpOASES::PL_LOW;
  options.enableEqualities = qpOASES::BT_TRUE;
  qpProblem.setOptions(options);
  int nWsr = 100;

  const auto fallbackOrThrow = [this](const char* stage, qpOASES::returnValue status) -> vector_t {
    ++consecutiveSolverFailures_;
    if (lastValidSolution_.size() > 0) {
      if (consecutiveSolverFailures_ == 1 || consecutiveSolverFailures_ % 500 == 0) {
        std::cerr << "[WeightedWbc] qpOASES " << stage << " failed with status "
                  << static_cast<int>(status) << "; reusing the last valid solution ("
                  << consecutiveSolverFailures_ << " consecutive failures).\n";
      }
      return lastValidSolution_;
    }
    throw std::runtime_error(std::string("WeightedWbc qpOASES ") + stage +
                             " failed with status " + std::to_string(static_cast<int>(status)));
  };

  const auto initStatus = qpProblem.init(H.data(), g.data(), A.data(), nullptr, nullptr,
                                         lbA.data(), ubA.data(), nWsr);
  if (initStatus != qpOASES::SUCCESSFUL_RETURN) {
    return fallbackOrThrow("initialization", initStatus);
  }

  vector_t qpSol(getNumDecisionVars());
  const auto solutionStatus = qpProblem.getPrimalSolution(qpSol.data());
  if (solutionStatus != qpOASES::SUCCESSFUL_RETURN || !qpSol.allFinite()) {
    return fallbackOrThrow("solution extraction", solutionStatus);
  }

  consecutiveSolverFailures_ = 0;
  lastValidSolution_ = qpSol;
  return qpSol;
}

Task WeightedWbc::formulateConstraints() {
  return formulateFloatingBaseEomTask() + formulateTorqueLimitsTask() + formulateFrictionConeTask() + formulateNoContactMotionTask();
}

Task WeightedWbc::formulateWeightedTasks(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period) {
  return formulateSwingLegTask() * weightSwingLeg_ + formulateBaseAccelTask(stateDesired, inputDesired, period) * weightBaseAccel_ +
         formulateContactForceTask(inputDesired) * weightContactForce_;
}

void WeightedWbc::loadTasksSetting(const std::string& taskFile, bool verbose) {
  WbcBase::loadTasksSetting(taskFile, verbose);

  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  std::string prefix = "weight.";
  if (verbose) {
    std::cerr << "\n #### WBC weight:";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, weightSwingLeg_, prefix + "swingLeg", verbose);
  loadData::loadPtreeValue(pt, weightBaseAccel_, prefix + "baseAccel", verbose);
  loadData::loadPtreeValue(pt, weightContactForce_, prefix + "contactForce", verbose);
}

}  // namespace legged
