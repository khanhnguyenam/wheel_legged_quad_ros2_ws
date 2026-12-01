#include "legged_wbc/WholeBodyController.hpp"
#include "legged_wbc/constraint/WholeBodyConstraints.hpp"
#include "legged_wbc/cost/TrackingCosts.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace wql {

WbcWheelGeometry buildWbcWheelGeometry(
    const RobotModelData& model, const Plane& ground, LegId leg,
    double radius, double offset)
{
    WbcWheelGeometry geometry;
    const auto i = toIndex(leg);
    if (i >= kLegCount || !std::isfinite(offset)) {
        geometry.frame.status = ValidationResult::failure("Invalid WBC wheel index or offset.");
        return geometry;
    }
    const auto& center = model.wheel_center[i];
    const auto& spin = model.wheel_fixed_frame[i];
    const auto& fixed = model.leg_fixed_frame[i];
    const auto u = model.evaluated_state.velocity();
    if (center.J_W.rows() != 3 || center.J_W.cols() != u.size()
        || spin.J_omega_W.rows() != 3 || spin.J_omega_W.cols() != u.size()
        || fixed.J_omega_W.rows() != 3 || fixed.J_omega_W.cols() != u.size()
        || !u.allFinite() || !center.J_W.allFinite()
        || !spin.J_omega_W.allFinite() || !fixed.J_omega_W.allFinite()) {
        geometry.frame.status = ValidationResult::failure("Invalid WBC wheel kinematics.");
        return geometry;
    }
    const Vector3 axis = model.wheel_axis_y_W[i];
    ContactFrameParameters frame_parameters;
    frame_parameters.wheel_radius_m = radius;
    geometry.frame = makeContactFrame(ground, center.pose_W.position + offset * axis,
                                      axis, frame_parameters);
    if (!geometry.frame) {
        return geometry;
    }

    const Vector3 lever = geometry.frame.pose_W.position - center.pose_W.position;
    const auto point = [&](const AngularKinematics& angular) {
        const Vector3 omega = angular.J_omega_W * u;
        PointKinematics p;
        p.pose_W = geometry.frame.pose_W;
        p.J_W = center.J_W - skew(lever) * angular.J_omega_W;
        p.Jdot_u_W = center.Jdot_u_W + angular.Jdot_u_omega_W.cross(lever)
            + omega.cross(omega.cross(lever));
        return p;
    };
    geometry.C = point(spin);
    geometry.C0 = point(fixed);

    // P10 Eq. (3) in vector form for a stationary local plane. Differentiate
    // zero material-point velocity at the moving wheel/plane contact locus.
    const Vector3 normal = geometry.frame.R_WC.col(2);
    const Vector3 omega = spin.J_omega_W * u;
    const Vector3 axis_dot = omega.cross(axis);
    const Vector3 radial = normal - normal.dot(axis) * axis;
    const Vector3 radial_dot = -normal.dot(axis_dot) * axis - normal.dot(axis) * axis_dot;
    const Vector3 unit_radial = radial.normalized();
    const Vector3 lever_dot = offset * axis_dot
        - radius / radial.norm() * (radial_dot - unit_radial.dot(radial_dot) * unit_radial);
    const Vector3 longitudinal = geometry.frame.R_WC.col(0);
    const Vector3 cross_rate = axis_dot.cross(normal);
    geometry.longitudinal_direction_rate_W = (cross_rate - longitudinal.dot(cross_rate) * longitudinal)
        / axis.cross(normal).norm();
    geometry.rolling_acceleration_W = omega.cross(omega.cross(lever) - lever_dot);
    if (!geometry.rolling_acceleration_W.allFinite() || !geometry.longitudinal_direction_rate_W.allFinite()
        || !geometry.C.Jdot_u_W.allFinite()
        || !geometry.C0.Jdot_u_W.allFinite()) {
        geometry.frame.status = ValidationResult::failure("Nonfinite rolling geometry.");
    }
    return geometry;
}

WholeBodyController::WholeBodyController(WbcParameters parameters, const QPSolver& solver)
    : parameters_(std::move(parameters)), hierarchy_(solver)
{
    if (parameters_.torque_limits_nm.size() != 16
        || !parameters_.torque_limits_nm.allFinite()
        || (parameters_.torque_limits_nm.array() <= 0.0).any()
        || !std::isfinite(parameters_.friction) || parameters_.friction <= 0.0
        || !std::isfinite(parameters_.posture_weight) || parameters_.posture_weight < 0.0) {
        throw std::invalid_argument("Invalid B2W WBC limits or weights.");
    }
    if (!parameters_.joint_limits.empty()
        && (parameters_.joint_limits.size() != 16
            || !std::isfinite(parameters_.joint_preview_s) || parameters_.joint_preview_s <= 0.0
            || std::any_of(parameters_.joint_limits.begin(), parameters_.joint_limits.end(),
                           [](const JointLimits& limit) { return !limit.valid(); }))) {
        throw std::invalid_argument("Invalid WBC joint motion preview or URDF limits.");
    }
    for (std::size_t i = 0; i < parameters_.joint_limits.size(); ++i) {
        parameters_.torque_limits_nm(i) = std::min(parameters_.torque_limits_nm(i), parameters_.joint_limits[i].torque_nm);
    }
    for (std::size_t i = 0; i < kLegCount; ++i) {
        if (!std::isfinite(parameters_.wheel_radius_m[i]) || parameters_.wheel_radius_m[i] <= 0.0
            || !std::isfinite(parameters_.tread_offset_m[i])) {
            throw std::invalid_argument("Invalid B2W WBC wheel geometry.");
        }
    }
}

WbcSolution WholeBodyController::solve(const RobotModelData& model, const Plane& ground,
                                       const WbcReference& ref) const
{
    constexpr Eigen::Index nu = 22;
    constexpr Eigen::Index nj = 16;
    WbcSolution out;
    auto invalid = [&](const std::string& message) {
        out.status = {SolveStatus::InvalidInput, {}, 0, 0, message};
        return out;
    };
    const auto valid = validate(model, nj, NumericalTolerances{});
    if (!valid) {
        return invalid(valid.message);
    }
    if (model.evaluated_state.jointCount() != nj
        || !validate(model.evaluated_state, NumericalTolerances{})
        || !std::isfinite(ref.minimum_normal_force_n) || ref.minimum_normal_force_n < 0.0
        || !std::isfinite(ref.com_tracking_weight) || ref.com_tracking_weight <= 0.0
        || !std::isfinite(ref.rolling_tracking_weight) || ref.rolling_tracking_weight <= 0.0
        || !ref.com_acceleration_W.allFinite() || !ref.base_angular_acceleration_B.allFinite()
        || (ref.joint_posture_acceleration.size() && ref.joint_posture_acceleration.size() != nj)
        || (ref.joint_posture_weight_scale.size() && (ref.joint_posture_weight_scale.size() != nj
            || ref.joint_posture_weight_scale.size() != ref.joint_posture_acceleration.size()
            || (ref.joint_posture_weight_scale.array() < 0.0).any()))
        || !ref.joint_posture_weight_scale.allFinite()
        || !ref.joint_posture_acceleration.allFinite()) {
        return invalid("Invalid WBC state or reference.");
    }

    Eigen::Index nc = 0;
    std::array<Eigen::Index, kLegCount> columns{};
    std::array<WbcWheelGeometry, kLegCount> wheels{};
    for (std::size_t i = 0; i < kLegCount; ++i) {
        columns[i] = ref.planned_support[i] ? nc++ : -1;
        if (!ref.wheel_acceleration_W[i].allFinite() || !std::isfinite(ref.swing_spin_acceleration[i])) {
            return invalid("Nonfinite WBC wheel reference.");
        }
        wheels[i] = buildWbcWheelGeometry(model, ground, static_cast<LegId>(i),
            parameters_.wheel_radius_m[i], parameters_.tread_offset_m[i]);
        if (!wheels[i].frame) {
            return invalid(wheels[i].frame.status.message);
        }
    }
    const auto constraints = buildWholeBodyConstraints(model, parameters_, wheels, columns, nc,
                                                       ref);
    const auto levels = buildWholeBodyTrackingCosts(model, ref, parameters_, wheels, columns, nc);
    const auto& hard = constraints.problem;
    auto result = hierarchy_.solve(hard, levels, true);
    out.status = std::move(result.solution);
    if (!out.status) {
        return out;
    }
    const auto& solution = out.status.x;
    out.udot = solution.head(nu);
    out.joint_udot = model.S_actuated * out.udot;
    out.torque = constraints.torque_map * solution + constraints.torque_bias;
    for (std::size_t i = 0; i < kLegCount; ++i) {
        if (columns[i] >= 0) {
            out.force_W[i] = solution.segment<3>(nu + 3 * columns[i]);
        }
    }
    const Eigen::Index rolling_rows = hard.beq.size() - 6;
    out.rolling_residual = nc ? (hard.Aeq.bottomRows(rolling_rows) * solution
        - hard.beq.tail(rolling_rows)).lpNorm<Eigen::Infinity>() : 0.0;
    const VectorX dynamics = constraints.inverse_dynamics * solution + model.h
        - model.S_actuated.transpose() * out.torque;
    out.dynamics_residual = dynamics.lpNorm<Eigen::Infinity>();
    out.level_residuals = std::move(result.level_residuals);
    return out;
}

}  // namespace wql
