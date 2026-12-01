#include "legged_interface/RobotModel.hpp"

#include "legged_common/MathUtils.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace wql {
namespace {

[[nodiscard]] ValidationResult validatePose(
    const Pose& pose, const NumericalTolerances& tolerances)
{
    if (!isFinite(pose.position)) {
        return ValidationResult::failure("Pose position is non-finite.");
    }
    return validateQuaternion(pose.orientation, tolerances.rotation);
}

[[nodiscard]] ValidationResult validatePoint(
    const PointKinematics& point, Eigen::Index n_u,
    const NumericalTolerances& tolerances)
{
    const ValidationResult pose_status = validatePose(point.pose_W, tolerances);
    if (!pose_status) {
        return pose_status;
    }
    if (point.J_W.rows() != 3 || point.J_W.cols() != n_u
        || !isFinite(point.J_W) || !isFinite(point.Jdot_u_W)) {
        return ValidationResult::failure("Invalid point Jacobian or Jdot*u.");
    }
    return ValidationResult::success();
}

[[nodiscard]] bool isCanonicalSelection(
    const MatrixX& actual, Eigen::Index rows, Eigen::Index n_u,
    Eigen::Index identity_column, double tolerance)
{
    if (actual.rows() != rows || actual.cols() != n_u
        || !isFinite(actual)) {
        return false;
    }
    MatrixX expected = MatrixX::Zero(rows, n_u);
    expected.block(0, identity_column, rows, rows).setIdentity();
    return (actual - expected).norm() <= tolerance;
}

[[nodiscard]] bool sameOrientation(
    const Quaternion& first, const Quaternion& second, double tolerance)
{
    // q and -q represent the same orientation.
    return std::min((first.coeffs() - second.coeffs()).norm(),
                    (first.coeffs() + second.coeffs()).norm()) <= tolerance;
}

}  // namespace

ValidationResult validate(const RobotModelData& data, Eigen::Index joint_count,
                          const NumericalTolerances& tolerances)
{
    if (joint_count <= 0 || !tolerances.isValid()
        || !data.wheel_parameters.isValid()
        || joint_count > std::numeric_limits<Eigen::Index>::max() - 6) {
        return ValidationResult::failure("Invalid model validation settings.");
    }

    const Eigen::Index n_u = 6 + joint_count;
    if (data.evaluated_state.jointCount() != joint_count
        || !validate(data.evaluated_state, tolerances)) {
        return ValidationResult::failure(
            "RobotModelData has no valid evaluation state.");
    }
    if (data.M.rows() != n_u || data.M.cols() != n_u
        || !isApproxSymmetric(data.M, tolerances.symmetry)) {
        return ValidationResult::failure(
            "Mass matrix has invalid dimension, entries, or symmetry.");
    }

    const MatrixX symmetric_M = 0.5 * (data.M + data.M.transpose());
    const Eigen::SelfAdjointEigenSolver<MatrixX> eigensolver(
        symmetric_M, Eigen::EigenvaluesOnly);
    if (eigensolver.info() != Eigen::Success
        || eigensolver.eigenvalues().minCoeff()
               <= tolerances.positive_semidefinite) {
        return ValidationResult::failure("Mass matrix is not positive definite.");
    }

    if (data.h.size() != n_u || !isFinite(data.h)
        || data.J_com_W.rows() != 3 || data.J_com_W.cols() != n_u
        || !isFinite(data.J_com_W)
        || !isFinite(data.com_position_W)
        || !isFinite(data.com_velocity_W)
        || !isFinite(data.Jdot_u_com_W)) {
        return ValidationResult::failure("Invalid bias or COM data.");
    }

    const ValidationResult base_status = validatePose(data.base_pose_WB, tolerances);
    if (!base_status) {
        return base_status;
    }

    for (std::size_t i = 0; i < kLegCount; ++i) {
        const ValidationResult point_status =
            validatePoint(data.wheel_center[i], n_u, tolerances);
        if (!point_status) {
            return ValidationResult::failure(
                "Invalid wheel center for leg " + std::to_string(i)
                + ": " + point_status.message);
        }
        if (!sameOrientation(data.wheel_center[i].pose_W.orientation,
                             data.leg_fixed_frame[i].orientation_W,
                             tolerances.rotation)) {
            return ValidationResult::failure(
                "Wheel-center and leg-fixed frame orientations disagree.");
        }
        for (const AngularKinematics* angular :
             {&data.leg_fixed_frame[i], &data.wheel_fixed_frame[i]}) {
            if (!validateQuaternion(angular->orientation_W, tolerances.rotation)
                || angular->J_omega_W.rows() != 3
                || angular->J_omega_W.cols() != n_u
                || !isFinite(angular->J_omega_W)
                || !isFinite(angular->Jdot_u_omega_W)) {
                return ValidationResult::failure(
                    "Invalid wheel-frame angular kinematics for leg "
                    + std::to_string(i) + ".");
            }
        }

        const Vector3& axis = data.wheel_axis_y_W[i];
        if (!isFinite(axis)
            || std::abs(axis.norm() - 1.0) > tolerances.rotation
            || (axis - data.leg_fixed_frame[i].orientation_W
                            * Vector3::UnitY()).norm() > tolerances.rotation
            || (axis - data.wheel_fixed_frame[i].orientation_W
                            * Vector3::UnitY()).norm() > tolerances.rotation) {
            return ValidationResult::failure(
                "Invalid wheel axis for leg " + std::to_string(i) + ".");
        }
    }

    if (!isCanonicalSelection(data.S_actuated, joint_count, n_u, 6,
                              tolerances.residual)
        || !isCanonicalSelection(data.S_floating_base, 6, n_u, 0,
                                 tolerances.residual)) {
        return ValidationResult::failure("Invalid selection matrices.");
    }

    return ValidationResult::success();
}

RobotModel::RobotModel(Eigen::Index joint_count, NumericalTolerances tolerances)
    : joint_count_(joint_count), tolerances_(tolerances)
{
    if (joint_count <= 0
        || joint_count > std::numeric_limits<Eigen::Index>::max() - 6
        || !tolerances.isValid()) {
        throw std::invalid_argument("Invalid RobotModel dimensions or tolerances.");
    }
}

RobotModel::~RobotModel() = default;

Eigen::Index RobotModel::jointCount() const noexcept
{
    return joint_count_;
}

Eigen::Index RobotModel::velocityDimension() const noexcept
{
    return 6 + joint_count_;
}

RobotModelEvaluation RobotModel::evaluate(const GeneralizedState& state) const
{
    const ValidationResult state_status = validate(state, tolerances_);
    if (!state_status) {
        return {state_status, {}};
    }
    if (state.jointCount() != joint_count_) {
        return {ValidationResult::failure("Unexpected joint count."), {}};
    }

    try {
        RobotModelData data = compute(state);
        data.evaluated_state = state;
        const ValidationResult data_status = validate(data, joint_count_, tolerances_);
        if (!data_status) {
            return {data_status, {}};
        }

        if ((data.base_pose_WB.position - state.p_WB).norm()
                > tolerances_.residual
            || !sameOrientation(data.base_pose_WB.orientation, state.q_WB,
                                tolerances_.rotation)) {
            return {ValidationResult::failure(
                        "Model base pose disagrees with input state."), {}};
        }

        const Vector3 expected_com_velocity = data.J_com_W * state.velocity();
        const double scale = 1.0 + expected_com_velocity.norm();
        if ((data.com_velocity_W - expected_com_velocity).norm()
            > tolerances_.residual * scale) {
            return {ValidationResult::failure(
                        "COM velocity disagrees with its Jacobian."), {}};
        }
        return {ValidationResult::success(), std::move(data)};
    } catch (const std::exception& error) {
        return {ValidationResult::failure(
                    "RobotModel backend failed: " + std::string(error.what())), {}};
    }
}

}  // namespace wql
