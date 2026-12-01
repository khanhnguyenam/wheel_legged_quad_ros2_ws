#pragma once

#include "legged_common/Types.hpp"
#include "legged_common/Validation.hpp"

namespace wql {

struct ContactFrameParameters {
    double wheel_radius_m{0.1};
    double minimum_axis_normal_sine{1.0e-6};
    double maximum_plane_distance_m{0.01};
    NumericalTolerances tolerances{};

    [[nodiscard]] bool isValid() const noexcept;
};

struct ContactFrameResult {
    ValidationResult status{};
    Pose pose_W{};
    Matrix3 R_WC{Matrix3::Identity()};
    Vector3 radius_direction_W{Vector3::Zero()};

    [[nodiscard]] explicit operator bool() const noexcept {
        return static_cast<bool>(status);
    }
};

// Computes ideal-disk contact geometry from the actual axle center, which
// already includes the lateral wheel offset. C0/C kinematics are built later.
[[nodiscard]] ContactFrameResult makeContactFrame(
    const Plane& terrain,
    const Vector3& wheel_center_W,
    const Vector3& wheel_axis_y_W,
    const ContactFrameParameters& parameters = {});

// Use a contact/endpoint position already computed by another geometry model.
// Only the axes are constructed here; no wheel-radius offset is added.
[[nodiscard]] ContactFrameResult makeContactFrameAtPoint(
    const Plane& terrain,
    const Vector3& contact_point_W,
    const Vector3& wheel_axis_y_W,
    const ContactFrameParameters& parameters = {});

}  // namespace wql
