#pragma once

#include <pinocchio/fwd.hpp>

#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <Eigen/Geometry>
#include <string>
#include <vector>

#include "legged_estimation/NormalizedContactDetector.h"

namespace legged {

struct PointFootContact {
  Eigen::Vector3d force = Eigen::Vector3d::Zero();
  NormalizedContactEstimate estimate;
};

// Pinocchio point-foot force reconstruction for the legged models.
class PointFootContactEstimator {
 public:
  PointFootContactEstimator(const ocs2::PinocchioInterface& model, const std::vector<std::string>& feet,
                            const std::string& imuFrame, NormalizedContactParameters parameters);
  std::array<PointFootContact, 4> update(std::int64_t stamp, const ocs2::vector_t& pos,
                                       const ocs2::vector_t& vel, const ocs2::vector_t& appliedEffort,
                                       const Eigen::Quaterniond& orientation, const Eigen::Vector3d& omega,
                                       const Eigen::Vector3d& specificForce);
  void reset();

 private:
  ocs2::PinocchioInterface model_;
  NormalizedContactDetector detector_;
  std::array<std::size_t, 4> feet_{};
  std::size_t imu_;
  std::int64_t lastStamp_ = 0;
  ocs2::vector_t lastVelocity_, filteredAcceleration_, filteredEffort_;
  std::array<int, 4> jointOffsets_{};
};

}  // namespace legged
