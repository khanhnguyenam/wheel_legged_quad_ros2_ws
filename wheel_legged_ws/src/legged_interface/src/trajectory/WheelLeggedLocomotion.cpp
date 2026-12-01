#include "legged_interface/WheelLeggedInterface.hpp"

#include <algorithm>
#include <cmath>

namespace wql {
namespace {

constexpr SupportMask kAll{true, true, true, true};

std::vector<WheelMotionSegment> wheelSegments(std::span<const BodySupportInterval> support,
                                               size_t leg, double previous_swing_time)
{
    std::vector<WheelMotionSegment> segments;
    for (size_t i = 0; i < support.size(); ++i) {
        const auto& interval = support[i];
        if (interval.contact[leg]) {
            segments.push_back({interval.duration, true, false});
        } else {
            const double elapsed = i == 0 ? previous_swing_time : 0.0;
            const double to_apex = (interval.duration - elapsed) / 2.0;
            // A replan after the apex contains only the descent segment.
            if (to_apex > .06) {
                segments.push_back({to_apex, false, true});
                segments.push_back({interval.duration - to_apex, false, false});
            } else {
                segments.push_back({interval.duration, false, false});
            }
        }
    }
    return segments;
}

}  // namespace

LocomotionPlan WheelLeggedInterface::planWheelLegged(const LocomotionState& state, const GaitSchedule& gait,
                                             PlanarCommand command, const LocomotionPlan* previous,
                                             double previous_elapsed) const
{
    LocomotionPlan result;
    result.gait = gait;
    const bool swing = gait.phase == GaitPhase::Swing;
    if (!std::isfinite(gait.duration) || gait.duration < .12
        || (gait.phase != GaitPhase::Shift && !swing)
        || toIndex(gait.swing_leg) >= kLegCount
        || !std::isfinite(command.forward_mps) || !std::isfinite(command.yaw_rad_s)
        || !state.com.p.allFinite() || !state.com.v.allFinite() || !state.com.a.allFinite()
        || !state.base_angles.p.allFinite() || !state.base_angles.v.allFinite() || !state.base_angles.a.allFinite()
        || !state.forward_W.allFinite() || state.forward_W.head<2>().norm() < 1e-6
        || !std::isfinite(state.ground_z) || !std::isfinite(state.mass_kg) || state.mass_kg <= 0.0) {
        result.status = {SolveStatus::InvalidInput, {}, 0, 0, "Invalid wheel-legged locomotion state or phase."};
        return result;
    }
    const auto profile = gaitProfile(gait.pattern);
    const bool trot = gait.pattern == GaitPattern::WheelLeggedTrot;
    std::vector<BodySupportInterval> support{{gait.duration, gait.support()}};
    if (!swing) {
        support.push_back({trot ? parameters_.wheel_legged_trot_swing_s : profile.swing_s, gait.nextSupport(), .046});
    }
    // Preview stance after touchdown so the final swing derivative must
    // match a valid rolling velocity, and the base sees the moving hull.
    support.push_back({parameters_.wheel_legged_preview_s, kAll});
    double horizon = 0.0;
    for (const auto& interval : support) {
        horizon += interval.duration;
    }

    const Vector3 forward = Vector3(state.forward_W.x(), state.forward_W.y(), 0.0).normalized();
    const double yaw_limit = usesSupportPair(gait.pattern) ? .85 * parameters_.pair_yaw_rate_limit
                                                         : parameters_.swing_yaw_rate_limit;
    const PlanarCommand rate{
        std::clamp(command.forward_mps, -parameters_.roll_speed_limit, parameters_.roll_speed_limit),
        std::clamp(command.yaw_rad_s, -yaw_limit, yaw_limit)};
    PlanarCommand initial_rate = rate;
    if (trot && std::abs(rate.forward_mps) > .3) {
        initial_rate.forward_mps = std::clamp(forward.dot(state.com.v),
                                             -parameters_.roll_speed_limit, parameters_.roll_speed_limit);
    }
    const PlanarArc nominal(horizon, state.com.p, forward, rate, Vector3::Zero(), initial_rate);
    const Plane terrain = state.terrain.valid ? state.terrain
        : Plane{Vector3(0.0, 0.0, state.ground_z), Vector3::UnitZ(), true};
    const auto ground = validate(terrain, NumericalTolerances{});
    if (!ground) {
        result.status = {SolveStatus::InvalidInput, {}, 0, 0, ground.message};
        return result;
    }
    const double height = terrain.normal_W.dot(state.com.p - terrain.point_W);
    const Vector3 feedback = .45 * std::sqrt(std::max(.1, height) / 9.81)
        * (rate.forward_mps * forward - state.com.v);
    const Vector3 foothold_correction = (feedback - feedback.dot(terrain.normal_W) * terrain.normal_W)
        .cwiseMax(Vector3::Constant(-.028)).cwiseMin(Vector3::Constant(.028));

    double violation = 0.0;
    double equality = 0.0;
    for (size_t i = 0; i < kLegCount; ++i) {
        const auto segments = wheelSegments(support, i, gait.swing_elapsed_s);
        auto& wheel = result.wheels[i];
        auto& path = wheel.motion_horizon.emplace();
        wheel.airborne = !support.front().contact[i];
        WheelMotionRequest request;
        request.segments = segments;
        request.initial = {state.wheel_contact_W[i], state.wheel_velocity_W[i], state.wheel_acceleration_W[i]};
        request.neutral_W = state.neutral_wheel_offset_W ? state.com.p + (*state.neutral_wheel_offset_W)[i]
                                                        : state.wheel_contact_W[i];
        request.direction_W = state.rolling_direction_W[i];
        request.ground_origin_W = terrain.point_W;
        request.ground_normal_W = terrain.normal_W;
        request.foothold_feedback_W = foothold_correction;
        request.body = &nominal;
        request.yaw_rate_rad_s = rate.yaw_rad_s;
        request.previous_elapsed = previous_elapsed;
        request.clearance = parameters_.swing_height_m;
        request.min_clearance = parameters_.min_swing_height_m;
        request.rolling_speed_limit = parameters_.wheel_legged_wheel_speed_limit_mps;
        if (previous && previous->wheels[i].motion_horizon) {
            request.previous = &*previous->wheels[i].motion_horizon;
        }
        result.status = optimizeWheelHorizon(solver_, request, parameters_.wheel_cost, path);
        if (!result.status) {
            result.limited_wheel = static_cast<LegId>(i);
            result.status.message = "wheel-legged wheel " + std::to_string(i) + ": " + result.status.message;
            return result;
        }
        violation = std::max(violation, result.status.inequality_violation);
        equality = std::max(equality, result.status.equality_residual);
    }

    BodyMotionRequest body;
    body.support = support;
    body.wheels = &result.wheels;
    body.nominal = &nominal;
    body.initial = {state.com, state.base_angles};
    body.yaw_origin_rad = std::atan2(forward.y(), forward.x());
    body.initial.attitude.p.z() = 0.0;
    body.initial.attitude.v.z() = previous ? previous->heading(previous_elapsed).rate_rad_s : state.base_angles.v.z();
    body.initial.attitude.a.z() = previous ? previous->heading(previous_elapsed).acceleration_rad_s2
                                         : state.base_angles.a.z();
    body.previous = previous && previous->body_horizon ? &*previous->body_horizon : nullptr;
    body.previous_elapsed = previous_elapsed;
    body.height_W = state.com_end_height_W.value_or(state.com.p.z());
    body.ground_origin_W = terrain.point_W;
    body.ground_normal_W = terrain.normal_W;
    body.inertia_B = state.inertia_B;
    body.mass_kg = state.mass_kg;
    body.support_margin_m = parameters_.support_margin_m;
    result.status = optimizeBodyHorizon(solver_, body, parameters_.base_cost, result.body_horizon.emplace());
    if (!result.status) {
        result.status.message = "wheel-legged base SQP: " + result.status.message;
        return result;
    }
    result.status.inequality_violation = std::max(violation, result.status.inequality_violation);
    result.status.equality_residual = std::max(equality, result.status.equality_residual);
    return result;
}

}  // namespace wql
