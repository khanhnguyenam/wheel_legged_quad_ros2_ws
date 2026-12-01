#pragma once

#include <pinocchio/fwd.hpp>

#include <array>
#include <cstdint>
#include <ocs2_core/Types.h>

namespace legged {

struct NormalizedContactEstimate {
  bool valid = false;
  bool stance = false;
  double probability = 0.0;
};

struct NormalizedContactParameters {
  double minimumVerticalForce = 5.0;
  double leaveVerticalForce = 5.0;
  double frictionMean = 1.0;
  double frictionStdDev = 0.25;
  double enterProbability = 0.45;
  double leaveProbability = 0.35;
  double maxGap = 0.05;
};

// SE25 §II-C. Adapted from the previous workspace's NormalizedContactDetector.
class NormalizedContactDetector {
 public:
  explicit NormalizedContactDetector(NormalizedContactParameters parameters = {});
  NormalizedContactEstimate update(std::size_t leg, std::int64_t stamp, const Eigen::Vector3d& force, bool valid);
  void reset();

 private:
  NormalizedContactParameters parameters_;
  std::array<std::int64_t, 4> stamps_{}, lastValid_{};
  std::array<bool, 4> stance_{};
};

}  // namespace legged
