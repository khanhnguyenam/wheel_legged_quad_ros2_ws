#include "legged_interface/constraint/ContactFrames.hpp"

#include "legged_common/Frames.hpp"

#include <cmath>

namespace wql {
namespace {

[[nodiscard]] ContactFrameResult makeFrameBasis(
    const Plane& terrain,
    const Vector3& wheel_axis_y_W,
    const ContactFrameParameters& parameters)
{
    ContactFrameResult result;

    if (!parameters.isValid()) {
        result.status = ValidationResult::failure(
            "Invalid contact-frame parameters.");
        return result;
    }

    const ValidationResult terrain_status =
        validate(terrain, parameters.tolerances);
    if (!terrain_status) {
        result.status = terrain_status;
        return result;
    }

    if (!wheel_axis_y_W.allFinite()) {
        result.status = ValidationResult::failure(
            "Wheel axis contains non-finite values.");
        return result;
    }

    const double axis_norm = wheel_axis_y_W.norm();
    if (!std::isfinite(axis_norm)
        || axis_norm < parameters.tolerances.minimum_norm) {
        result.status = ValidationResult::failure(
            "Wheel axis has invalid length.");
        return result;
    }

    const Vector3 axis_y_W = wheel_axis_y_W / axis_norm;
    const Vector3 normal_W = terrain.normal_W;

    // P10, Sec. II-B: c_x = normalize(w_y x n).
    const Vector3 rolling = axis_y_W.cross(normal_W);
    const double rolling_norm = rolling.norm();
    if (!std::isfinite(rolling_norm)
        || rolling_norm < parameters.minimum_axis_normal_sine) {
        result.status = ValidationResult::failure(
            "Wheel axis is nearly parallel to terrain normal.");
        return result;
    }

    const Vector3 c_x_W = rolling / rolling_norm;
    const Vector3 c_z_W = normal_W;
    const Vector3 c_y_W = c_z_W.cross(c_x_W).normalized();

    result.R_WC.col(0) = c_x_W;
    result.R_WC.col(1) = c_y_W;
    result.R_WC.col(2) = c_z_W;

    if (!isRotationMatrix(result.R_WC, parameters.tolerances.rotation)) {
        result.status = ValidationResult::failure(
            "Computed contact frame is not a rotation matrix.");
        return result;
    }

    const Vector3 radial =
        -normal_W + normal_W.dot(axis_y_W) * axis_y_W;
    const double radial_norm = radial.norm();
    if (!std::isfinite(radial_norm)
        || radial_norm < parameters.minimum_axis_normal_sine) {
        result.status = ValidationResult::failure(
            "Contact radius direction is undefined.");
        return result;
    }

    result.radius_direction_W = radial / radial_norm;
    result.pose_W.orientation = Quaternion(result.R_WC);
    result.status = ValidationResult::success();
    return result;
}

}  // namespace

bool ContactFrameParameters::isValid() const noexcept
{
    return std::isfinite(wheel_radius_m)
        && wheel_radius_m > 0.0
        && std::isfinite(minimum_axis_normal_sine)
        && minimum_axis_normal_sine > 0.0
        && minimum_axis_normal_sine < 1.0
        && std::isfinite(maximum_plane_distance_m)
        && maximum_plane_distance_m >= 0.0
        && tolerances.isValid();
}

ContactFrameResult makeContactFrame(
    const Plane& terrain,
    const Vector3& wheel_center_W,
    const Vector3& wheel_axis_y_W,
    const ContactFrameParameters& parameters)
{
    ContactFrameResult result =
        makeFrameBasis(terrain, wheel_axis_y_W, parameters);
    if (!result) {
        return result;
    }

    if (!wheel_center_W.allFinite()) {
        result.status = ValidationResult::failure(
            "Wheel center contains non-finite values.");
        return result;
    }

    result.pose_W.position =
        wheel_center_W
        + parameters.wheel_radius_m * result.radius_direction_W;

    if (!result.pose_W.position.allFinite()) {
        result.status = ValidationResult::failure(
            "Computed contact position is non-finite.");
    }
    return result;
}

ContactFrameResult makeContactFrameAtPoint(
    const Plane& terrain,
    const Vector3& contact_point_W,
    const Vector3& wheel_axis_y_W,
    const ContactFrameParameters& parameters)
{
    ContactFrameResult result =
        makeFrameBasis(terrain, wheel_axis_y_W, parameters);
    if (!result) {
        return result;
    }

    if (!contact_point_W.allFinite()) {
        result.status = ValidationResult::failure(
            "Contact point contains non-finite values.");
        return result;
    }

    // The supplied point already includes OWCM's contact geometry.
    result.pose_W.position = contact_point_W;
    return result;
}

}  // namespace wql
