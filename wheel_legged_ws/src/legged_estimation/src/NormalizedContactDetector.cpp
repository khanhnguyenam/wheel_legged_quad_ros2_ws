#include "legged_estimation/NormalizedContactDetector.h"

#include <cmath>
#include <stdexcept>

namespace legged {

NormalizedContactDetector::NormalizedContactDetector(NormalizedContactParameters p) : parameters_(p) {
  if (!std::isfinite(p.minimumVerticalForce) || p.minimumVerticalForce <= 0.0 ||
      !std::isfinite(p.leaveVerticalForce) || p.leaveVerticalForce <= 0.0 ||
      p.leaveVerticalForce > p.minimumVerticalForce ||
      !std::isfinite(p.frictionMean) || p.frictionMean < 0.0 ||
      !std::isfinite(p.frictionStdDev) || p.frictionStdDev <= 0.0 ||
      !std::isfinite(p.enterProbability) || p.enterProbability > 1.0 ||
      !std::isfinite(p.leaveProbability) || p.leaveProbability < 0.0 ||
      p.leaveProbability >= p.enterProbability || !std::isfinite(p.maxGap) || p.maxGap <= 0.0) {
    throw std::invalid_argument("Invalid normalized contact parameters");
  }
}

NormalizedContactEstimate NormalizedContactDetector::update(std::size_t leg, std::int64_t stamp,
                                                            const Eigen::Vector3d& force, bool valid) {
  if (leg >= stance_.size() || stamp <= stamps_[leg]) {
    return {};
  }
  const auto& p = parameters_;
  if (lastValid_[leg] > 0 && (stamp - lastValid_[leg]) * 1e-9 > p.maxGap) {
    stance_[leg] = false;
  }
  stamps_[leg] = stamp;
  if (!valid || !force.allFinite() || force.z() < -p.leaveVerticalForce) {
    return {};
  }
  const double loadThreshold = stance_[leg] ? p.leaveVerticalForce : p.minimumVerticalForce;
  lastValid_[leg] = stamp;
  if (force.z() <= loadThreshold) {
    stance_[leg] = false;
    return {true, false, 0.0};
  }
  const double friction = std::hypot(force.x(), force.y()) / force.z();
  if (!std::isfinite(friction)) {
    stance_[leg] = false;
    return {};
  }
  const double probability = 0.5 * std::erfc((friction - p.frictionMean) / (p.frictionStdDev * std::sqrt(2.0)));
  stance_[leg] = stance_[leg] ? probability >= p.leaveProbability : probability > p.enterProbability;
  return {true, stance_[leg], probability};
}

void NormalizedContactDetector::reset() {
  stamps_ = {};
  lastValid_ = {};
  stance_ = {};
}

}  // namespace legged
