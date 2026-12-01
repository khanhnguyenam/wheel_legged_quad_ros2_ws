// Rejects MPC commands when the measured base orientation is unsafe.

#pragma once

#include <cmath>
#include <iostream>

#include <ocs2_centroidal_model/AccessHelperFunctions.h>

namespace legged {
using namespace ocs2;
using namespace ocs2::centroidal_model;

class SafetyChecker {
 public:
  explicit SafetyChecker(const CentroidalModelInfo& info) : info_(info) {}

  bool check(const SystemObservation& observation, const vector_t&, const vector_t&) const {
    const vector_t pose = getBasePose(observation.state, info_);
    if (pose(5) > M_PI_2 || pose(5) < -M_PI_2) {
      std::cerr << "[SafetyChecker] Orientation safety check failed!" << std::endl;
      return false;
    }
    return true;
  }

 private:
  const CentroidalModelInfo& info_;
};

}  // namespace legged
