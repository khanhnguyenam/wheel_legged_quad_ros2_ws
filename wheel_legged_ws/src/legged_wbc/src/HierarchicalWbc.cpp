//
// Created by qiayuan on 22-12-23.
//

#include "legged_wbc/HierarchicalWbc.h"

#include "legged_wbc/HoQp.h"

#include <stdexcept>
#include <string>
#include <iostream>

namespace legged {
vector_t HierarchicalWbc::update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode,
                                 scalar_t period) {
  WbcBase::update(stateDesired, inputDesired, rbdStateMeasured, mode, period);

  Task task0 = formulateFloatingBaseEomTask() + formulateTorqueLimitsTask() + formulateFrictionConeTask() + formulateNoContactMotionTask();
  Task task1 = formulateBaseAccelTask(stateDesired, inputDesired, period) + formulateSwingLegTask();
  Task task2 = formulateContactForceTask(inputDesired);

  try {
    std::shared_ptr<HoQp> hoQp0;
    std::shared_ptr<HoQp> hoQp1;
    try {
      hoQp0 = std::make_shared<HoQp>(task0);
    } catch (const std::exception& e) {
      throw std::runtime_error(std::string("task0: ") + e.what());
    }
    try {
      hoQp1 = std::make_shared<HoQp>(task1, hoQp0);
    } catch (const std::exception& e) {
      throw std::runtime_error(std::string("task1: ") + e.what());
    }

    vector_t solution;
    try {
      HoQp hoQp2(task2, hoQp1);
      solution = hoQp2.getSolutions();
    } catch (const std::exception& e) {
      throw std::runtime_error(std::string("task2: ") + e.what());
    }
    if (!solution.allFinite()) {
      throw std::runtime_error("non-finite solution");
    }
    consecutiveSolverFailures_ = 0;
    lastValidSolution_ = solution;
    return solution;
  } catch (const std::exception& e) {
    ++consecutiveSolverFailures_;
    constexpr size_t kMaximumFallbackCycles = 10;
    if (lastValidSolution_.size() == getNumDecisionVars() &&
        consecutiveSolverFailures_ <= kMaximumFallbackCycles) {
      if (consecutiveSolverFailures_ == 1) {
        std::cerr << "[HierarchicalWbc] " << e.what()
                  << "; reusing the last valid solution for up to "
                  << kMaximumFallbackCycles << " cycles.\n";
      }
      return lastValidSolution_;
    }
    throw std::runtime_error(std::string("HierarchicalWbc failed after ") +
                             std::to_string(consecutiveSolverFailures_) +
                             " consecutive cycles: " + e.what());
  }
}

}  // namespace legged
