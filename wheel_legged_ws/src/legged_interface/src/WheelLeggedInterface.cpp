#include "legged_interface/WheelLeggedInterface.hpp"

#include "legged_interface/constraint/SupportSegment.hpp"
#include "legged_interface/trajectory/BaseTrajectoryOptimizer.hpp"
#include "legged_interface/trajectory/WheelTrajectoryOptimizer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wql {
namespace {

QPResult invalid(const std::string& message)
{
    return {SolveStatus::InvalidInput, {}, 0, 0, message};
}

}  // namespace

HeadingSample LocomotionPlan::heading(double time) const
{
    if (body_horizon) {
        const auto angles = body_horizon->sample(time).attitude;
        return {angles.p.z(), angles.v.z(), angles.a.z()};
    }
    return turn ? turn->heading(time) : HeadingSample{};
}

TrajectoryPoint LocomotionPlan::sampleCom(double time) const
{
    if (body_horizon) {
        return body_horizon->sample(time).com;
    }
    auto sample = com.sample(time);
    if (turn) {
        const auto correction = turn->baseOffset(time);
        sample.p += correction.p;
        sample.v += correction.v;
        sample.a += correction.a;
    }
    return sample;
}

WheelLeggedInterface::WheelLeggedInterface(const QPSolver& solver, LocomotionParameters parameters)
    : solver_(solver), parameters_(parameters)
{
    const std::array positive{parameters.drive_speed_limit, parameters.drive_yaw_rate_limit,
        parameters.trot_speed_limit, parameters.trot_reverse_speed_limit,
        parameters.roll_speed_limit, parameters.swing_roll_limit,
        parameters.yaw_rate_limit, parameters.swing_yaw_rate_limit, parameters.pair_yaw_rate_limit,
        parameters.touchdown_step_m, parameters.swing_height_m, parameters.min_swing_height_m,
        parameters.support_margin_m, parameters.shift_margin_m, parameters.wheel_legged_trot_transfer_s,
        parameters.wheel_legged_trot_swing_s, parameters.wheel_legged_preview_s, parameters.wheel_legged_wheel_speed_limit_mps};
    if (std::any_of(positive.begin(), positive.end(), [](double v) { return !std::isfinite(v) || v <= 0.0; })
        || !valid(parameters.wheel_cost) || !valid(parameters.base_cost)
        || parameters.wheel_legged_trot_transfer_s < .12 || parameters.wheel_legged_trot_swing_s < .12
        || parameters.wheel_legged_preview_s < .12 || parameters.roll_speed_limit > parameters.wheel_legged_wheel_speed_limit_mps
        || parameters.min_swing_height_m > parameters.swing_height_m
        || parameters.swing_height_m > 0.086 || parameters.shift_margin_m < parameters.support_margin_m) {
        throw std::invalid_argument("Invalid wheel-legged planning parameters.");
    }
}

LocomotionPlan WheelLeggedInterface::plan(const LocomotionState& state, const GaitSchedule& gait,
                                         PlanarCommand command, const LocomotionPlan* previous,
                                         double previous_elapsed) const
{
    if (usesWheelLegged(gait.pattern)) {
        auto plan = planWheelLegged(state, gait, command, previous, previous_elapsed);
        if (!plan.status && plan.status.status != SolveStatus::InvalidInput && std::abs(command.yaw_rad_s) > .02) {
            // Fixed axles can run out of lateral reach before the next
            // scheduled lift. Re-solve the horizon at a feasible yaw rate.
            // The base spline still starts at the preceding angular rate.
            for (const double scale : {.65, .35, 0.0}) {
                auto limited = command;
                limited.yaw_rad_s *= scale;
                auto candidate = planWheelLegged(state, gait, limited, previous, previous_elapsed);
                if (candidate.status) {
                    return candidate;
                }
            }
        }
        return plan;
    }
    const double velocity = gait.pattern == GaitPattern::Trot
        ? std::clamp(command.forward_mps, -parameters_.trot_reverse_speed_limit, parameters_.trot_speed_limit)
        : command.forward_mps;
    LocomotionPlan result;
    result.gait = gait;
    const auto profile = gaitProfile(gait.pattern);
    result.gait.side_stepping = (gait.pattern == GaitPattern::StaticWalk || gait.pattern == GaitPattern::Trot)
        && command.lateral_mps != 0.0;
    const auto active = gait.support();
    const auto next = gait.nextSupport();
    const auto support_count = std::count(active.begin(), active.end(), true);
    const auto next_count = std::count(next.begin(), next.end(), true);
    if (gait.duration <= 0.0 || !std::isfinite(gait.duration) || !std::isfinite(command.forward_mps)
        || !std::isfinite(command.yaw_rad_s) || !std::isfinite(command.lateral_mps)
        || (state.drive_initial_twist && (!std::isfinite(state.drive_initial_twist->forward_mps)
            || !std::isfinite(state.drive_initial_twist->yaw_rad_s)))
        || (state.pivot_center_W && !state.pivot_center_W->allFinite())
        || !std::isfinite(gait.lateral_placement_m) || !std::isfinite(state.ground_z)
        || (state.com_end_height_W && (!std::isfinite(*state.com_end_height_W)
            || *state.com_end_height_W <= state.ground_z + .1)) || toIndex(gait.swing_leg) >= kLegCount
        || support_count < 2 || next_count < 2
        || (gait.phase == GaitPhase::Swing && gait.duration <= profile.apex_hold_s) || !state.com.p.allFinite()
        || !state.com.v.allFinite() || state.com.p.z() <= state.ground_z + 0.1
        || !state.forward_W.allFinite() || state.forward_W.head<2>().norm() < 1e-6
        || (profile.step_support.empty() && gait.phase != GaitPhase::Roll)
        || gait.pattern == GaitPattern::Stance
        || (gait.phase != GaitPhase::Roll && gait.phase != GaitPhase::Shift && gait.phase != GaitPhase::Swing)) {
        result.status = invalid("Invalid locomotion phase, state, or command.");
        return result;
    }
    const Vector3 forward = Vector3(state.forward_W.x(), state.forward_W.y(), 0.0).normalized();
    const auto initial_twist = gait.pattern == GaitPattern::Drive && gait.phase == GaitPhase::Roll
        ? state.drive_initial_twist : std::nullopt;
    const double limit = initial_twist ? parameters_.drive_speed_limit
        : (gait.phase == GaitPhase::Swing ? parameters_.swing_roll_limit : parameters_.roll_speed_limit);
    const bool turning_trot = gait.phase == GaitPhase::Roll && gait.pattern == GaitPattern::Trot
        && std::abs(command.yaw_rad_s) > 1e-6;
    const bool heading_only_roll = gait.phase == GaitPhase::Roll
        && gait.pattern != GaitPattern::Drive && !profile.roll_before_step && !turning_trot;
    const bool stationary_support = !result.gait.side_stepping
        && (gait.phase == GaitPhase::Shift || heading_only_roll
            || (gait.phase == GaitPhase::Swing && !profile.rolling_support));
    const bool turning_hybrid_trot = gait.phase == GaitPhase::Roll && gait.pattern == GaitPattern::HybridTrot
        && std::abs(command.yaw_rad_s) > 1e-6;
    // Leave extra longitudinal and yaw tracking margin before lifting a pair.
    const double forward_limit = turning_trot ? std::min(limit, .032)
        : (turning_hybrid_trot ? std::min(limit, .045) : limit);
    const double roll_speed = stationary_support ? 0.0 : std::clamp(velocity, -forward_limit, forward_limit);
    double yaw_limit = initial_twist ? parameters_.drive_yaw_rate_limit : gait.phase == GaitPhase::Swing
        ? std::min(parameters_.swing_yaw_rate_limit, parameters_.yaw_rate_limit) : parameters_.yaw_rate_limit;
    if (usesSupportPair(gait.pattern)) {
        yaw_limit = std::min(yaw_limit, parameters_.pair_yaw_rate_limit);
    }
    if (turning_hybrid_trot) {
        yaw_limit = std::min(yaw_limit, .12);
    }
    // With two supports the body pivots about an underactuated support line.
    // Their heading correction is scheduled in a separate all-contact phase.
    const bool heading_allowed = gait.phase == GaitPhase::Roll
        || (gait.phase == GaitPhase::Swing && support_count >= 3
            && gait.pattern != GaitPattern::StandingPace && gait.pattern != GaitPattern::PawUp);
    const double yaw_rate = heading_allowed ? std::clamp(command.yaw_rad_s, -yaw_limit, yaw_limit) : 0.0;
    if (std::abs(yaw_rate) > 1e-6 || initial_twist) {
        Vector3 correction = Vector3::Zero();
        if (state.pivot_center_W) {
            correction.head<2>() = state.pivot_center_W->head<2>() - state.com.p.head<2>();
            const double distance = correction.norm();
            if (distance > .047) {
                correction *= .047 / distance;
            }
        }
        result.turn.emplace(gait.duration, state.com.p, forward, PlanarCommand{roll_speed, yaw_rate},
                            correction, initial_twist);
    }

    Vector3 support_displacement = Vector3::Zero();
    double wheel_violation = 0.0;
    for (std::size_t i = 0; i < kLegCount; ++i) {
        const auto& contact = state.wheel_contact_W[i];
        Vector3 tangent = state.rolling_direction_W[i];
        tangent.z() = 0.0;
        if (!contact.allFinite() || !tangent.allFinite() || tangent.norm() < 1e-6) {
            result.status = invalid("Invalid wheel contact or rolling direction.");
            return result;
        }
        tangent.normalize();
        auto& wheel = result.wheels[i];
        if (!active[i]) {
            auto touchdown = contact;
            const bool lateral_pair = gait.pattern == GaitPattern::StandingPace && support_count == 2;
            touchdown.z() = state.ground_z - (lateral_pair ? .005 : 0.0);
            const double step = velocity == 0.0 || gait.pattern == GaitPattern::PawUp ? 0.0 : std::copysign(parameters_.touchdown_step_m, velocity);
            const double target = gait.pattern == GaitPattern::PawUp ? 0.0 : step
                + gait.duration * roll_speed
                + 0.08 * (velocity - state.com.v.dot(forward));
            Eigen::Vector2d travel(target, 0.);
            double lateral_limit = .018;
            if (result.gait.side_stepping) {
                // Fixed-axle B2W changes its lateral foothold while unloaded.
                // Stance wheels retain the hard no-slip constraint.
                lateral_limit = gait.pattern == GaitPattern::Trot ? .17 : .12;
                travel.y() = std::clamp(5.0 * command.lateral_mps, -lateral_limit, lateral_limit);
            }
            if (gait.pattern == GaitPattern::StandingPace && support_count == 3) {
                travel = Eigen::Vector2d(0.0, gait.lateral_placement_m);
                lateral_limit = .10;
            }
            auto wheel_parameters = parameters_;
            if (lateral_pair) {
                // Capture the lateral fall early, with a lower arc and a
                // foothold slightly farther toward the swinging side.
                travel.y() = i % 2 == 0 ? -.048 : .048;
                lateral_limit = .066;
                wheel_parameters.min_swing_height_m = .031;
                wheel_parameters.swing_height_m = .041;
            }
            if (gait.pattern == GaitPattern::Trot && !result.gait.side_stepping && state.neutral_wheel_offset_W) {
                // Project the neutral foothold using wheel-legged, Eq. (10).
                // Use CoM capture feedback for the fixed-axle B2W support pair.
                const Vector3 desired_velocity = velocity * forward;
                const Vector3 correction = .20 * (state.com.v - desired_velocity);
                const Vector3 foothold = state.com.p + (*state.neutral_wheel_offset_W)[i]
                    + .36 * desired_velocity + correction;
                const Vector3 move = foothold - contact;
                double longitudinal = move.dot(forward);
                if (velocity != 0.0) {
                    // Keep a forward swing objective even when the measured
                    // wheel already lies ahead of the nominal stance point.
                    const double sign = std::copysign(1.0, velocity);
                    const double progress = std::min(.044, .65 * gait.duration * std::abs(velocity));
                    longitudinal = sign * std::clamp(sign * longitudinal, progress, .060);
                }
                travel = Eigen::Vector2d(longitudinal, move.dot(Vector3::UnitZ().cross(forward)));
                lateral_limit = .041;
            }
            if (result.turn) {
                // Add the yaw displacement of the nominal touchdown. The
                // existing travel term already accounts for forward motion.
                const auto end = result.turn->point(contact, gait.duration);
                const Vector3 correction = end.p - contact - gait.duration * roll_speed * forward;
                travel.x() += correction.dot(forward);
                travel.y() += correction.dot(Vector3::UnitZ().cross(forward));
                lateral_limit = std::max(lateral_limit, .085);
            }
            result.status = optimizeSwingWheel(solver_, contact, touchdown, forward, gait.duration,
                                            travel, lateral_limit, profile.apex_hold_s, wheel_parameters, wheel);
        } else if (result.turn) {
            if (initial_twist && !result.turn->rotates()) {
                const double projection = forward.dot(tangent);
                wheel.rolling_arc.emplace(gait.duration, contact, tangent,
                    PlanarCommand{roll_speed * projection, 0.0}, Vector3::Zero(),
                    PlanarCommand{initial_twist->forward_mps * projection, 0.0});
            } else {
                wheel.rolling_arc = result.turn;
            }
            wheel.arc_start_W = contact;
            continue;
        } else {
            result.status = optimizeRollingWheel(solver_, contact, tangent, gait.duration,
                                              roll_speed * tangent.dot(forward), wheel, parameters_.wheel_cost);
            if (result.status) {
                support_displacement += wheel.sample(gait.duration).p - contact;
            }
        }
        if (!result.status) {
            result.status.message = "Wheel " + std::to_string(i) + " TO: " + result.status.message;
            return result;
        }
        wheel_violation = std::max(wheel_violation, result.status.inequality_violation);
    }
    Vector3 displacement = support_displacement / support_count;
    if (result.turn) {
        displacement = result.turn->center(gait.duration).p - state.com.p;
    }
    if (gait.phase == GaitPhase::Swing && gait.pattern == GaitPattern::Trot) {
        Vector3 midpoint = Vector3::Zero();
        for (const auto& contact : state.wheel_contact_W) {
            midpoint += contact / kLegCount;
        }
        displacement = .70 * (midpoint - state.com.p) + .45 * gait.duration * velocity * forward;
        displacement.z() = 0.;
    }
    if (gait.phase == GaitPhase::Swing && gait.pattern == GaitPattern::StandingPace && support_count == 2) {
        if (const auto pair = supportSegment(state.wheel_contact_W, active)) {
            const double distance = pair->normal.dot(state.com.p.head<2>() - pair->center);
            displacement.head<2>() = .65 * distance * pair->normal;
            displacement += .35 * gait.duration * velocity * forward;
        }
    }
    if (result.gait.side_stepping) {
        // Bias the CoM toward the moving center of the feet. The lift-off ZMP
        // constraints place it within the upcoming three-wheel support region.
        Vector3 center = Vector3::Zero();
        for (const auto& contact : state.wheel_contact_W) {
            center += contact / kLegCount;
        }
        displacement = center - state.com.p + support_displacement / support_count
            + .6 * gait.duration * command.lateral_mps * Vector3::UnitZ().cross(forward);
        displacement.z() = 0.0;
    } else if (gait.phase == GaitPhase::Shift) {
        Vector3 center = Vector3::Zero();
        for (std::size_t i = 0; i < kLegCount; ++i) {
            if (next[i]) {
                center += state.wheel_contact_W[i] / next_count;
            }
        }
        const double center_weight = next_count == 2 ? 1.0 : 0.86;
        displacement = center_weight * (center - state.com.p);
        displacement.z() = 0.0;
    }
    result.status = optimizeBaseTrajectory(solver_, state, result.gait, result.wheels, displacement,
                              parameters_, result.com, result.turn);
    result.status.inequality_violation = std::max(wheel_violation, result.status.inequality_violation);
    if (!result.status) {
        result.status.message = "Base TO: " + result.status.message;
    }
    return result;
}

}  // namespace wql
