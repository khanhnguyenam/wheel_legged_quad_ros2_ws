#include "legged_estimation/PointFootContactEstimator.h"

#include <array>
#include <cmath>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include "legged_estimation/StateEstimateBase.h"

namespace legged {

PointFootContactEstimator::PointFootContactEstimator(const ocs2::PinocchioInterface& model,
                                                     const std::vector<std::string>& feet,
                                                     const std::string& imuFrame,
                                                     NormalizedContactParameters parameters)
    : model_(model), detector_(parameters), imu_(model.getModel().getFrameId(imuFrame)) {
  const auto& pin = model_.getModel();
  if (pin.nq != 18 || pin.nv != 18 || feet.size() != feet_.size()) {
    throw std::invalid_argument("Point-foot NCDM requires four legs with three joints per leg");
  }
  for (std::size_t i = 0; i < feet_.size(); ++i) {
    feet_[i] = pin.getFrameId(feet[i]);
    if (feet_[i] >= pin.nframes) {
      throw std::invalid_argument("Unknown foot frame: " + feet[i]);
    }
    const auto calf = pin.frames[feet_[i]].parentJoint;
    const auto thigh = pin.parents[calf];
    const auto hip = pin.parents[thigh];
    const int offset = pin.joints[hip].idx_v();
    if (offset < 6 || offset + 2 >= pin.nv || pin.joints[thigh].idx_v() != offset + 1 ||
        pin.joints[calf].idx_v() != offset + 2) {
      throw std::invalid_argument("Unexpected foot joint chain: " + feet[i]);
    }
    jointOffsets_[i] = offset;
  }
}

std::array<PointFootContact, 4> PointFootContactEstimator::update(
    std::int64_t stamp, const ocs2::vector_t& pos, const ocs2::vector_t& vel, const ocs2::vector_t& appliedEffort,
    const Eigen::Quaterniond& orientation, const Eigen::Vector3d& omega, const Eigen::Vector3d& specificForce) {
  std::array<PointFootContact, 4> result{};
  if (pos.size() != 12 || vel.size() != 12 || appliedEffort.size() != 12 || !pos.allFinite() || !vel.allFinite() ||
      !appliedEffort.allFinite() || !orientation.coeffs().allFinite() ||
      std::abs(orientation.squaredNorm() - 1.0) > 0.01 || !omega.allFinite() || !specificForce.allFinite()) {
    reset();
    return result;
  }

  const auto& pin = model_.getModel();
  auto& data = model_.getData();
  // The IMU in the source models is aligned with base. Absolute translation and constant
  // world-frame base velocity cancel from the joint rows of rigid-body dynamics.
  ocs2::vector_t q = ocs2::vector_t::Zero(pin.nq);
  ocs2::vector_t v = ocs2::vector_t::Zero(pin.nv);
  q.segment<3>(3) = quatToZyx(orientation).reverse();
  q.tail<12>() = pos;
  v.segment<3>(3) = getEulerAnglesZyxDerivativesFromLocalAngularVelocity<ocs2::scalar_t>(q.segment<3>(3), omega);
  v.tail<12>() = vel;

  if (stamp == lastStamp_) {
    return result;
  }
  const double dt = (stamp - lastStamp_) * 1e-9;
  if (lastStamp_ <= 0 || dt <= 0.0 || dt > 0.05) {
    reset();
    lastStamp_ = stamp;
    lastVelocity_ = v;
    filteredAcceleration_ = ocs2::vector_t::Zero(pin.nv);
    filteredEffort_ = appliedEffort;
    return result;
  }

  pinocchio::computeJointJacobians(pin, data, q);
  pinocchio::updateFramePlacements(pin, data);

  ocs2::vector_t acceleration = (v - lastVelocity_) / dt;
  acceleration.head<3>() = orientation * specificForce + pin.gravity.linear();
  if (imu_ < pin.nframes) {
    const Eigen::Vector3d offset = data.oMf[imu_].translation() - q.head<3>();
    const Eigen::Vector3d omegaWorld = orientation * omega;
    const Eigen::Vector3d angularAcceleration =
        getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<ocs2::scalar_t>(q.segment<3>(3), acceleration.segment<3>(3));
    acceleration.head<3>() -= angularAcceleration.cross(offset) + omegaWorld.cross(omegaWorld.cross(offset));
  }

  // Apply the same filter to motion and actuator data to limit phase mismatch.
  const double alpha = -std::expm1(-75.0 * dt);
  filteredAcceleration_ += alpha * (acceleration - filteredAcceleration_).eval();
  filteredEffort_ += alpha * (appliedEffort - filteredEffort_).eval();
  lastVelocity_ = v;
  lastStamp_ = stamp;

  const ocs2::vector_t residual = pinocchio::rnea(pin, data, q, v, filteredAcceleration_).tail<12>() - filteredEffort_;
  for (std::size_t i = 0; i < feet_.size(); ++i) {
    ocs2::matrix_t jacobian = ocs2::matrix_t::Zero(6, pin.nv);
    pinocchio::getFrameJacobian(pin, data, feet_[i], pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
    const int col = jointOffsets_[i];
    const Eigen::Matrix3d a = jacobian.block<3, 3>(0, col).transpose();
    Eigen::Matrix3d lhs = a.transpose() * a;
    lhs.diagonal().array() += 1e-5;
    result[i].force = lhs.ldlt().solve(a.transpose() * residual.segment<3>(col - 6));
    result[i].estimate = detector_.update(i, stamp, result[i].force, result[i].force.allFinite());
  }
  return result;
}

void PointFootContactEstimator::reset() {
  lastStamp_ = 0;
  detector_.reset();
}

}  // namespace legged
