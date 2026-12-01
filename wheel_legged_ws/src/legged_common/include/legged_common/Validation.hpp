#pragma once

#include "legged_common/MathUtils.hpp"
#include "legged_common/Parameters.hpp"
#include "legged_common/Types.hpp"

#include <cmath>
#include <string>
#include <utility>

namespace wql {

    struct ValidationResult {
        bool valid{};
        std::string message{};

        [[nodiscard]] static ValidationResult success() {
            return {true, ""};
        }

        [[nodiscard]] static ValidationResult failure(std::string message) {
            return {false, std::move(message)};
        }

        [[nodiscard]] explicit operator bool() const noexcept {
            return valid;
        }
    };

    [[nodiscard]] inline ValidationResult validate (const Timestamp& timestamp) {
        if (!timestamp.isValid()) {
            return ValidationResult::failure("Timestamp is invalid.");
        }

        return ValidationResult::success();
    }

    [[nodiscard]] inline ValidationResult validateQuaternion (const Quaternion& quaternion, const double tolerance) {
        if (!quaternion.coeffs().allFinite()) {
            return ValidationResult::failure("Quaternion contains non-finite values");
        }

        if (!std::isfinite(tolerance) || tolerance <= 0.0
            || tolerance >= 1.0) {
            return ValidationResult::failure("Tolerance is not finite or negative");
        }

        if (std::abs(quaternion.norm() - 1.0) > tolerance) {
            return ValidationResult::failure("Quaternion is not normalized");
        }

        return ValidationResult::success();
    }

    [[nodiscard]] inline ValidationResult validate (const GeneralizedState& state, const NumericalTolerances& tolerances) {
        if (!tolerances.isValid()) {
            return ValidationResult::failure("Numerical tolerances are invalid.");
        }

        if (!state.hasConsistentJointDimensions()) {
            return ValidationResult::failure("Joint position and velocity dimensions are inconsistent.");
        }

        if (!isFinite(state.p_WB) || !isFinite(state.v_WB)
            || !isFinite(state.omega_B) || !isFinite(state.q_joint)
            || !isFinite(state.dq_joint)) {
            return ValidationResult::failure("Generalized state contains non-finite values");
        }

        const ValidationResult quaternion_result = validateQuaternion(state.q_WB, tolerances.rotation);
        if (!quaternion_result) {
            return quaternion_result;
        }

        return ValidationResult::success();
    }

    [[nodiscard]] inline ValidationResult validate (const RawSensors& sensors, const NumericalTolerances& tolerances) {
        const ValidationResult timestamp_result = validate(sensors.stamp);

        if (!timestamp_result) {
            return timestamp_result;
        }

        if (!tolerances.isValid()) {
            return ValidationResult::failure("Numerical tolerances are invalid");
        }

        if (sensors.q_joint.size() != sensors.dq_joint.size()) {
            return ValidationResult::failure("Sensor joint position and velocity dimensions differ");
        }

        if (sensors.tau_motor_est.size() != sensors.q_joint.size()) {
            return ValidationResult::failure("Motor torque dimension differs from joint dimension");
        }

        if (!isFinite(sensors.imu_accel_B)
            || !isFinite(sensors.imu_gyro_B)
            || !isFinite(sensors.q_joint)
            || !isFinite(sensors.dq_joint)
            || !isFinite(sensors.tau_motor_est)) {
            return ValidationResult::failure("Sensor data contains non-finite values");
        }

        return validateQuaternion(sensors.imu_attitude_WB, tolerances.rotation);
    }

    [[nodiscard]] inline ValidationResult validate (const Plane& plane, const NumericalTolerances& tolerances) {
        if (!tolerances.isValid()) {
            return ValidationResult::failure("Numerical tolerances are invalid");
        }

        if (!plane.valid) {
            return ValidationResult::failure("Terrain plane is not marked valid");
        }

        if (!isFinite(plane.point_W) || !isFinite(plane.normal_W)) {
            return ValidationResult::failure("Terrain plane contains non-finite values");
        }

        if (std::abs(plane.normal_W.norm() - 1.0) > tolerances.rotation) {
            return ValidationResult::failure("Terrain normal is not normalized");
        }

        return ValidationResult::success();
    }

} // namespace wql
