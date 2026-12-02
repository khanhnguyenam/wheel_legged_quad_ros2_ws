#include "legged_controllers/gait/HybridLocomotion.hpp"
#include "legged_controllers/gait/BrakeTarget.hpp"

#include "legged_interface/constraint/SupportSegment.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <utility>

namespace wql {
namespace {

constexpr double kRollDuration = 1.25;
constexpr double kDriveTransition = .65;
constexpr double kDriveLinearAcceleration = .85;
constexpr double kDriveYawAcceleration = 1.6;
constexpr double kSideShiftDuration = .82;
constexpr double kSideSwingDuration = .64;
constexpr double kBrakeDuration = .38;
constexpr double kContactConfirm = 0.025;
constexpr double kSettleDuration = 0.25;
constexpr double kTrotRecoveryDuration = .65;
constexpr double kWheelLeggedReplanPeriod = .14;
constexpr double kTouchdownTimeout = 0.60;
constexpr double kMaxLowering = 0.027;

bool readyToLift(const LocomotionState& state, const SupportMask& upcoming, GaitPattern pattern, bool side_stepping)
{
    if (const auto pair = supportSegment(state.wheel_contact_W, upcoming)) {
        if (usesWheelLegged(pattern)) {
            const Eigen::Vector2d offset = state.com.p.head<2>() - pair->center;
            Eigen::Vector2d relative_velocity = state.com.v.head<2>();
            if (state.com.v.head<2>().norm() > .25) {
                // Check lateral motion relative to the moving line of the two support wheels.
                for (std::size_t i = 0; i < upcoming.size(); ++i) {
                    if (upcoming[i]) {
                        relative_velocity -= .5 * state.wheel_velocity_W[i].head<2>();
                    }
                }
            }
            return state.base_tilt_rad < .12 && std::abs(pair->normal.dot(offset)) < .017
                && std::abs(pair->normal.dot(relative_velocity)) < .06
                && std::abs(pair->tangent.dot(offset)) < pair->half_length - .05;
        }
        if (pattern != GaitPattern::Trot && pattern != GaitPattern::StandingPace) {
            return readyForPairLift(state.com, *pair);
        }
        const Eigen::Vector2d offset = state.com.p.head<2>() - pair->center;
        const double tolerance = pattern == GaitPattern::StandingPace ? .069 : .026;
        return std::abs(pair->normal.dot(offset)) < tolerance
            && std::abs(pair->normal.dot(state.com.v.head<2>())) < .048
            && std::abs(pair->tangent.dot(offset)) < pair->half_length - .055;
    }
    const auto hull = supportPolygon(state.wheel_contact_W, upcoming);
    if (usesWheelLegged(pattern)) {
        // The planner carries nonzero longitudinal velocity through lift-off.
        return hull.valid() && state.base_tilt_rad < .14
            && (hull.outward * state.com.p.head<2>() - hull.offset).maxCoeff() < -.014
            && state.com.v.head<2>().norm() < .16;
    }
    return hull.valid()
        && (hull.outward * state.com.p.head<2>() - hull.offset).maxCoeff() < (side_stepping ? -.014 : -.027)
        && state.com.v.head<2>().norm() < 0.09;
}

}  // namespace

void HybridLocomotion::reset()
{
    plan_.reset();
    reference_ = {};
    start_time_ = 0.0;
    plan_time_ = 0.0;
    phase_duration_s_ = 0.0;
    last_plan_attempt_ = 0.0;
    ++phase_generation_;
    phase_heading_rad_ = 0.0;
    phase_command_ = {};
    pivot_center_W_.reset();
    contact_since_.fill(-1.0);
    left_ground_.fill(false);
    step_index_ = 0;
    shift_corrections_ = 0;
    consecutive_exchanges_ = 0;
    stance_setup_index_ = 0;
    pawup_done_ = false;
    initialized_ = false;
}

void HybridLocomotion::select(GaitPattern requested)
{
    if (requested != reference_.pattern) {
        step_index_ = 0;
        shift_corrections_ = 0;
        consecutive_exchanges_ = 0;
        stance_setup_index_ = 0;
        pawup_done_ = false;
        reference_.pattern = requested;
    }
}

GaitPhase HybridLocomotion::firstPhase(GaitPattern pattern, PlanarCommand command) const
{
    const auto profile = gaitProfile(pattern);
    if (pattern == GaitPattern::Drive || profile.roll_before_step) {
        return GaitPhase::Roll;
    }
    if (command.yaw_rad_s != 0.0 && usesSupportPair(pattern) && !usesWheelLegged(pattern)
        && (pattern != GaitPattern::StandingPace || stance_setup_index_ >= kLegCount)) {
        return GaitPhase::Roll;
    }
    return GaitPhase::Shift;
}

void HybridLocomotion::start(GaitPhase phase, double time, const LocomotionState& state,
                             PlanarCommand command)
{
    const auto profile = gaitProfile(reference_.pattern);
    const bool adjusting_stance = reference_.pattern == GaitPattern::StandingPace
        && stance_setup_index_ < kLegCount;
    auto timing = adjusting_stance ? gaitProfile(GaitPattern::StaticWalk) : profile;
    if (reference_.pattern == GaitPattern::WheelLeggedTrot) {
        timing.load_shift_s = wheel_legged_trot_transfer_s_;
        timing.swing_s = wheel_legged_trot_swing_s_;
    }
    const bool side_stepping = (reference_.pattern == GaitPattern::StaticWalk
        || reference_.pattern == GaitPattern::Trot) && command.lateral_mps != 0.0;
    const bool driving = phase == GaitPhase::Roll && reference_.pattern == GaitPattern::Drive;
    PlanarCommand initial_twist;
    if (driving && reference_.phase == GaitPhase::Roll && plan_ && plan_->turn && plan_->turn->continuous()) {
        initial_twist = plan_->turn->twist(time - start_time_);
    }
    const double delta_forward = std::abs(initial_twist.forward_mps - command.forward_mps);
    const double delta_yaw = std::abs(initial_twist.yaw_rad_s - command.yaw_rad_s);
    const bool transitioning = driving && (delta_forward > .001 || delta_yaw > .001);
    const double ramp_duration = std::max({kDriveTransition, 2.0 * delta_forward / kDriveLinearAcceleration,
                                          2.0 * delta_yaw / kDriveYawAcceleration});
    const double shift_duration = side_stepping && reference_.pattern == GaitPattern::Trot ? .45
        : side_stepping ? kSideShiftDuration : timing.load_shift_s;
    const double swing_duration = side_stepping && reference_.pattern == GaitPattern::Trot ? .35
        : side_stepping ? kSideSwingDuration : timing.swing_s;
    const double duration = phase == GaitPhase::Roll ? (transitioning ? ramp_duration : kRollDuration)
        : phase == GaitPhase::Shift ? (shift_corrections_ ? 1.65 : shift_duration) : swing_duration;
    GaitSchedule gait{phase, reference_.swing_leg, duration, reference_.pattern};
    if (!timing.step_support.empty()) {
        const auto step = adjusting_stance ? stance_setup_index_ : step_index_;
        gait.step_support = timing.step_support[step];
        if (side_stepping && reference_.pattern == GaitPattern::StaticWalk) {
            constexpr std::array<std::size_t, 4> left{1, 3, 0, 2};
            constexpr std::array<std::size_t, 4> right{0, 2, 1, 3};
            gait.step_support->fill(true);
            (*gait.step_support)[(command.lateral_mps > 0.0 ? left : right)[step]] = false;
        }
        const auto leg = std::find(gait.step_support->begin(), gait.step_support->end(), false);
        const auto index = std::distance(gait.step_support->begin(), leg);
        gait.swing_leg = static_cast<LegId>(index);
        if (adjusting_stance) {
            // Bring the two lateral support lines inward by stepping, since a
            // fixed wheel can move sideways only when it is unloaded.
            const Vector3 side = Vector3::UnitZ().cross(state.forward_W).normalized();
            double center_lateral = 0.;
            for (const auto& p : state.wheel_contact_W) {
                center_lateral += side.dot(p) / kLegCount;
            }
            const double desired = center_lateral + (index % 2 == 0 ? -.123 : .123);
            gait.lateral_placement_m = std::clamp(desired - side.dot(state.wheel_contact_W[index]), -.10, .10);
        }
    }
    const auto begin = std::chrono::steady_clock::now();
    const bool wheel_legged = usesWheelLegged(gait.pattern);
    auto initial = wheel_legged ? wheel_leggedState(state) : state;
    if (driving) {
        initial.drive_initial_twist = initial_twist;
    }
    if (driving || side_stepping || (reference_.pattern == GaitPattern::Trot && phase == GaitPhase::Shift)) {
        // Recover nominal stance height while all four wheels carry the body.
        initial.com_end_height_W = nominal_com_height_W_;
    }
    const bool pivot = command.forward_mps == 0.0 && command.yaw_rad_s != 0.0;
    if (!pivot) {
        pivot_center_W_.reset();
    } else if (!pivot_center_W_) {
        pivot_center_W_ = state.com.p;
    }
    if (phase == GaitPhase::Roll) {
        initial.pivot_center_W = pivot_center_W_;
    }
    double starting_heading = reference_.heading.angle_rad;
    if (phase == GaitPhase::Roll && command.yaw_rad_s != 0.0) {
        // Anchor the next arc near the measured heading if tread resistance
        // prevents following the previous one. Keep the unwrapped revolution.
        const double tracking_error = std::remainder(starting_heading - state.measured_heading_rad,
                                                     2.0 * std::numbers::pi);
        starting_heading += std::clamp(tracking_error, -.12, .12) - tracking_error;
        const Eigen::AngleAxisd correction(starting_heading - reference_.heading.angle_rad, Vector3::UnitZ());
        initial.forward_W = correction * state.forward_W;
    }
    initial.neutral_wheel_offset_W = neutral_wheel_offset_W_;
    const Eigen::AngleAxisd heading_rotation(starting_heading, Vector3::UnitZ());
    for (auto& offset : *initial.neutral_wheel_offset_W) {
        offset = heading_rotation * offset;
    }
    if (reference_.pattern == GaitPattern::StandingPace) {
        initial.com_end_height_W = nominal_com_height_W_ - .10;
    }
    const auto* previous = wheel_legged && plan_ && plan_->body_horizon ? &*plan_ : nullptr;
    auto next_plan = planner_.plan(initial, gait, command, previous, elapsedInPlan(time));
    if (wheel_legged && phase == GaitPhase::Shift && !next_plan.status
        && next_plan.status.status != SolveStatus::InvalidInput) {
        // While all wheels are still loaded, pick a feasible next swing if
        // the prescribed order would leave a stretched wheel in stance.
        const auto count = profile.step_support.size();
        const auto limited = next_plan.limited_wheel;
        for (const bool unload_limited : {true, false}) {
            for (size_t offset = 1; offset < count && !next_plan.status; ++offset) {
                const size_t step = (step_index_ + offset) % count;
                const auto& support = profile.step_support[step];
                if ((limited && !support[toIndex(*limited)]) != unload_limited) {
                    continue;
                }
                auto candidate_gait = gait;
                candidate_gait.step_support = support;
                candidate_gait.swing_leg = static_cast<LegId>(
                    std::distance(support.begin(), std::find(support.begin(), support.end(), false)));
                auto candidate = planner_.plan(initial, candidate_gait, command, previous, elapsedInPlan(time));
                if (candidate.status) {
                    step_index_ = step;
                    gait = candidate_gait;
                    next_plan = std::move(candidate);
                }
            }
            if (next_plan.status) {
                break;
            }
        }
    }
    reference_.plan_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - begin).count();
    double preview_entry = 0.0;
    if (!next_plan.status && phase == GaitPhase::Swing && previous
        && reference_.phase == GaitPhase::Shift && previous->gait.nextSupport() == gait.support()) {
        // The measured state at lift-off may briefly lie outside the new
        // wheel QP's initial bounds. The retained plan already includes a
        // verified swing for this support mask and a continuous boundary.
        reference_.plan_warning = next_plan.status.message;
        preview_entry = previous->gait.duration;
        starting_heading = phase_heading_rad_;
        next_plan = std::move(*plan_);
        next_plan.gait = gait;
    }
    if (!next_plan.status) {
        reference_.plan_warning = next_plan.status.message;
        if (((driving && reference_.phase == GaitPhase::Roll) || wheel_legged) && plan_ && plan_->status
            && std::all_of(reference_.support.begin(), reference_.support.end(), [](bool c) { return c; })) {
            startBrake(time, wheel_legged ? &state : nullptr);
        } else {
            reference_.fault = next_plan.status.message;
        }
        return;
    }
    if (preview_entry == 0.0) {
        reference_.plan_warning.clear();
    }
    reference_.plan_violation = next_plan.status.inequality_violation;
    plan_ = std::move(next_plan);
    phase_heading_rad_ = starting_heading;
    phase_command_ = command;
    reference_.heading = plan_->heading(0.0);
    reference_.heading.angle_rad += phase_heading_rad_;
    reference_.turn_in_progress = plan_->turn && plan_->turn->rotates();
    reference_.recover_turn_contacts = false;
    reference_.phase = phase;
    reference_.swing_leg = gait.swing_leg;
    reference_.support = gait.support();
    reference_.centroidal = phase == GaitPhase::Swing
        && (reference_.pattern == GaitPattern::Trot
            || (reference_.pattern == GaitPattern::StandingPace
                && std::count(reference_.support.begin(), reference_.support.end(), true) == 2));
    start_time_ = time;
    ++phase_generation_;
    plan_time_ = time - preview_entry;
    last_plan_attempt_ = time;
    phase_duration_s_ = duration;
    contact_since_.fill(-1.0);
    left_ground_.fill(false);
    sampleHeading(time);
}

double HybridLocomotion::elapsedInPlan(double time) const
{
    if (!plan_ || !plan_->body_horizon) {
        return time - start_time_;
    }
    const double elapsed = time - plan_time_;
    return reference_.phase == GaitPhase::Shift ? std::min(elapsed, plan_->gait.duration) : elapsed;
}

LocomotionState HybridLocomotion::wheel_leggedState(const LocomotionState& measured) const
{
    auto initial = measured;
    initial.com_end_height_W = measured.ground_z + nominal_clearance_m_;
    initial.neutral_wheel_offset_W = neutral_wheel_offset_W_;
    const Eigen::AngleAxisd rotate(reference_.heading.angle_rad, Vector3::UnitZ());
    for (auto& offset : *initial.neutral_wheel_offset_W) {
        offset = rotate * offset;
    }
    return initial;
}

void HybridLocomotion::refreshWheelLegged(double time, const LocomotionState& state, PlanarCommand command)
{
    if (pending_wheel_legged_) {
        if (pending_wheel_legged_->result.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            return;
        }
        auto previous = std::move(*pending_wheel_legged_);
        pending_wheel_legged_.reset();
        auto [candidate, duration_ms] = previous.result.get();
        if (previous.phase == phase_generation_ && plan_ && plan_->body_horizon
            && time - previous.start < .20 && time - start_time_ < phase_duration_s_) {
            reference_.plan_ms = duration_ms;
            if (candidate.status) {
                reference_.plan_warning.clear();
                reference_.plan_violation = candidate.status.inequality_violation;
                phase_heading_rad_ = reference_.heading.angle_rad - candidate.heading(time - previous.start).angle_rad;
                phase_command_ = previous.command;
                plan_time_ = previous.start;
                plan_ = std::move(candidate);
                sampleHeading(time);
            } else {
                reference_.plan_warning = candidate.status.message;
            }
        }
    }

    const double elapsed = time - start_time_;
    const double remaining = phase_duration_s_ - elapsed;
    if (!plan_ || !plan_->body_horizon || time - last_plan_attempt_ < kWheelLeggedReplanPeriod || remaining < .32
        || (reference_.phase == GaitPhase::Swing && std::abs(elapsed - phase_duration_s_ / 2.) <= .10)) {
        return;
    }
    auto gait = plan_->gait;
    gait.duration = remaining;
    gait.swing_elapsed_s = gait.phase == GaitPhase::Swing ? elapsed : 0.0;
    last_plan_attempt_ = time;
    pending_wheel_legged_.emplace(PendingPlan{time, phase_generation_, command,
        std::async(std::launch::async, [this, initial = wheel_leggedState(state), gait, command,
                                      previous = *plan_, stamp = elapsedInPlan(time)] {
            const auto begin = std::chrono::steady_clock::now();
            auto plan = planner_.plan(initial, gait, command, &previous, stamp);
            const double millis = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - begin).count();
            return std::pair(std::move(plan), millis);
        })});
}

void HybridLocomotion::sampleHeading(double time)
{
    reference_.attitude_rpy.reset();
    if (!plan_) {
        return;
    }
    const auto phase = reference_.phase;
    const double elapsed = elapsedInPlan(time);
    if (phase == GaitPhase::Brake) {
        const auto yaw = brake_heading_.sample(elapsed);
        reference_.heading = {yaw.p.x(), yaw.v.x(), yaw.a.x()};
    } else if (phase == GaitPhase::Roll || phase == GaitPhase::Shift || phase == GaitPhase::Swing) {
        if (plan_->body_horizon) {
            auto angles = plan_->body_horizon->sample(elapsed).attitude;
            angles.p.z() += phase_heading_rad_;
            reference_.attitude_rpy = angles;
            reference_.heading = {angles.p.z(), angles.v.z(), angles.a.z()};
        } else {
            reference_.heading = plan_->heading(elapsed);
            reference_.heading.angle_rad += phase_heading_rad_;
        }
    }
}

void HybridLocomotion::startBrake(double time, const LocomotionState* measured)
{
    const double elapsed = elapsedInPlan(time);
    TrajectoryPoint com = plan_->sampleCom(elapsed);
    HeadingSample heading = reference_.heading;
    if (measured) {
        // Re-anchor a stop at the actual landed stance. A preview sampled
        // beyond touchdown can have advanced farther than the real wheels.
        com = {measured->com.p, measured->com.v};
        heading.rate_rad_s = measured->base_angles.v.z();
        heading.acceleration_rad_s2 = 0.0;
    }
    brake_duration_s_ = std::max({measured ? .65 : kBrakeDuration, 1.5 * com.v.head<2>().norm() / kDriveLinearAcceleration,
                                  1.5 * std::abs(heading.rate_rad_s) / kDriveYawAcceleration});
    const auto stop = [duration = brake_duration_s_](const TrajectoryPoint& initial) {
        return QuinticSpline(duration, initial, {initial.p + .5 * duration * initial.v});
    };
    brake_heading_ = stop({Vector3(heading.angle_rad, 0., 0.),
                          Vector3(heading.rate_rad_s, 0., 0.),
                          Vector3(heading.acceleration_rad_s2, 0., 0.)});
    for (size_t i = 0; i < kLegCount; ++i) {
        auto& wheel = plan_->wheels[i];
        auto initial = wheel.sample(elapsed);
        if (measured) {
            const auto& tangent = measured->rolling_direction_W[i];
            initial = {measured->wheel_contact_W[i], tangent * tangent.dot(measured->wheel_velocity_W[i])};
        }
        wheel = {};
        wheel.first = stop(initial);
    }
    plan_->turn.reset();
    plan_->body_horizon.reset();
    ++phase_generation_;
    if (measured) {
        WheelPositions final_contacts;
        for (std::size_t i = 0; i < kLegCount; ++i) {
            final_contacts[i] = plan_->wheels[i].first.sample(brake_duration_s_).p;
        }
        Vector3 target = brakeTarget(com.p, com.v, brake_duration_s_, measured->wheel_contact_W,
                                     final_contacts, brake_footprint_preview_);
        target.z() = measured->ground_z + nominal_clearance_m_;
        if (measured->terrain.valid) {
            const auto& normal = measured->terrain.normal_W;
            target.z() -= normal.head<2>().dot(target.head<2>() - com.p.head<2>()) / normal.z();
        }
        plan_->com = QuinticSpline(brake_duration_s_, com, {target});
    } else {
        plan_->com = stop(com);
    }
    reference_.phase = GaitPhase::Brake;
    start_time_ = time;
}

void HybridLocomotion::updateSwing(double elapsed, double time, const LocomotionState& state,
                                  const SupportMask& observed)
{
    const double duration = phase_duration_s_;
    const auto planned = plan_->gait.support();
    const bool pair = std::count(planned.begin(), planned.end(), true) == 2;
    bool all_returned = true;
    bool all_lifted = true;
    for (std::size_t i = 0; i < kLegCount; ++i) {
        if (usesWheelLegged(reference_.pattern) && !planned[i] && !observed[i]) {
            reference_.support[i] = false;
        }
        if (planned[i] || reference_.support[i]) {
            continue;
        }
        left_ground_[i] = left_ground_[i] || !observed[i];
        all_lifted &= left_ground_[i];
        const double clearance = state.terrain.valid
            ? state.terrain.normal_W.dot(state.wheel_contact_W[i] - state.terrain.point_W)
            : state.wheel_contact_W[i].z() - state.ground_z;
        if (observed[i] && left_ground_[i] && elapsed > 0.74 * duration && clearance < .018) {
            if (contact_since_[i] < 0.0) {
                contact_since_[i] = time;
            }
            const bool confirmed = time - contact_since_[i] >= (pair ? 0.011 : kContactConfirm);
            if (confirmed) {
                reference_.support[i] = true;
                reference_.wheels[i] = {state.wheel_contact_W[i]};
            }
            all_returned &= confirmed;
        } else {
            contact_since_[i] = -1.0;
            all_returned = false;
        }
    }
    if (all_returned) {
        reference_.phase = GaitPhase::Touchdown;
        reference_.support.fill(true);
        if (usesWheelLegged(reference_.pattern)) {
            return;
        }
        reference_.heading = {reference_.heading.angle_rad};
        reference_.turn_in_progress = false;
        reference_.support.fill(true);
        start_time_ = time;
        const bool recover_pair = pair && phase_command_.yaw_rad_s != 0.0;
        reference_.recover_turn_contacts = recover_pair;
        reference_.centroidal = reference_.centroidal || recover_pair;
        reference_.com = reference_.centroidal || recover_pair
            ? TrajectoryPoint{state.com.p + (recover_pair ? .10 : .12) * state.com.v}
            : TrajectoryPoint{plan_->sampleCom(elapsed).p};
        if (reference_.pattern == GaitPattern::Trot) {
            // Recover over four wheels if the diagonal exchange is skipped.
            // Recenter before the next load transfer and restore stance height.
            Vector3 center = Vector3::Zero();
            for (const auto& contact : state.wheel_contact_W) {
                center += contact / kLegCount;
            }
            center.z() = nominal_com_height_W_;
            touchdown_com_ = QuinticSpline(plan_->gait.side_stepping ? .30 : kTrotRecoveryDuration, state.com, {center});
            reference_.com = touchdown_com_.sample(0.0);
        }
        for (std::size_t i = 0; i < kLegCount; ++i) {
            reference_.wheels[i] = {state.wheel_contact_W[i]};
        }
    } else if (elapsed >= duration + kTouchdownTimeout) {
        reference_.fault = all_lifted ? "Swing wheels did not regain contact."
                                      : "A swing wheel did not clear the ground.";
    }
}

std::array<CentroidalKnot, 6> HybridLocomotion::centroidalHorizon(
    double time, const LocomotionState& state) const
{
    constexpr double dt = 0.055;
    const auto profile = gaitProfile(reference_.pattern);
    const bool continuous = reference_.pattern == GaitPattern::Trot;
    const auto next = continuous ? profile.step_support[(step_index_ + 1) % profile.step_support.size()]
                                 : SupportMask{true, true, true, true};
    const double elapsed = time - start_time_;
    std::array<CentroidalKnot, 6> horizon;
    for (std::size_t k = 0; k < horizon.size(); ++k) {
        auto& knot = horizon[k];
        const double sample_time = elapsed + dt * (k + .5);
        const bool exchange = k > 0 && sample_time > plan_->gait.duration + .10;
        knot.duration_s = dt;
        const bool restoring = reference_.phase == GaitPhase::Touchdown;
        knot.contacts = exchange && !restoring ? next : reference_.support;
        knot.com_target = restoring ? reference_.com : plan_->sampleCom(sample_time);
        for (std::size_t i = 0; i < kLegCount; ++i) {
            knot.contact_W[i] = k == 0 || restoring ? state.wheel_contact_W[i]
                                                    : plan_->wheels[i].sample(sample_time).p;
            knot.contact_W[i].z() = state.ground_z;
        }
    }
    return horizon;
}

HybridReference HybridLocomotion::update(double time, const LocomotionState& state,
                                         const SupportMask& observed, PlanarCommand command, GaitPattern requested)
{
    if (!reference_.fault.empty()) {
        return reference_;
    }
    sampleHeading(time);
    if (std::abs(command.forward_mps) < .012) {
        command.forward_mps = 0.0;
    }
    if (std::abs(command.yaw_rad_s) < .018 || requested == GaitPattern::PawUp) {
        command.yaw_rad_s = 0.0;
    }
    if (std::abs(command.lateral_mps) < .008 || command.yaw_rad_s != 0.0
        || (requested != GaitPattern::Drive && requested != GaitPattern::StaticWalk
            && requested != GaitPattern::Crawl && requested != GaitPattern::HybridCrawl
            && requested != GaitPattern::Trot && requested != GaitPattern::WheelLeggedTrot)) {
        command.lateral_mps = 0.0;
    }
    if (command.lateral_mps != 0.0) {
        requested = (requested == GaitPattern::Trot || requested == GaitPattern::WheelLeggedTrot)
                && std::abs(command.forward_mps) < .012
            ? GaitPattern::Trot : GaitPattern::StaticWalk;
    }
    if (requested == GaitPattern::Drive) {
        command.forward_mps = std::clamp(command.forward_mps, -drive_speed_limit_, drive_speed_limit_);
        command.yaw_rad_s = std::clamp(command.yaw_rad_s, -drive_yaw_rate_limit_, drive_yaw_rate_limit_);
    }
    const bool commanded = command.forward_mps != 0.0 || command.yaw_rad_s != 0.0 || command.lateral_mps != 0.0;
    if (!commanded) {
        pawup_done_ = false;
    }
    const bool all_contact = std::all_of(observed.begin(), observed.end(), [](bool c) { return c; });

    if (reference_.phase == GaitPhase::Hold) {
        select(requested);
        if (!initialized_) {
            initialized_ = true;
            nominal_com_height_W_ = state.com.p.z();
            nominal_clearance_m_ = state.com.p.z() - state.ground_z;
            reference_.com = {state.com.p};
            for (std::size_t i = 0; i < kLegCount; ++i) {
                reference_.wheels[i] = {state.wheel_contact_W[i]};
                neutral_wheel_offset_W_[i] = state.wheel_contact_W[i] - state.com.p;
            }
        }
        if (commanded && all_contact && requested != GaitPattern::Stance && !pawup_done_) {
            start(firstPhase(requested, command), time, state, command);
        }
    } else if (reference_.phase == GaitPhase::Brake) {
        if (time - start_time_ >= brake_duration_s_) {
            reference_.com = plan_->sampleCom(brake_duration_s_);
            for (std::size_t i = 0; i < kLegCount; ++i) {
                reference_.wheels[i] = plan_->wheels[i].sample(brake_duration_s_);
            }
            reference_.phase = GaitPhase::Hold;
            reference_.turn_in_progress = false;
            pivot_center_W_.reset();
            select(requested);
        }
    } else if (reference_.phase == GaitPhase::Touchdown) {
        const bool pace = reference_.pattern == GaitPattern::StandingPace && reference_.centroidal;
        const bool trot = reference_.pattern == GaitPattern::Trot;
        const auto planned = plan_->gait.support();
        const bool turning_pair = phase_command_.yaw_rad_s != 0.0
            && std::count(planned.begin(), planned.end(), true) == 2;
        const double settle_duration = trot ? (plan_->gait.side_stepping ? .30 : kTrotRecoveryDuration) : plan_->gait.side_stepping ? .12
            : (pace ? .70 : ((reference_.centroidal || turning_pair) ? .52 : kSettleDuration));
        if (trot) {
            reference_.com = touchdown_com_.sample(time - start_time_);
        }
        if (pace || turning_pair || trot) {
            const auto contact_count = std::count(observed.begin(), observed.end(), true);
            if (contact_count >= 2) {
                const auto previous = reference_.support;
                reference_.support = observed;
                for (std::size_t i = 0; i < kLegCount; ++i) {
                    if (!observed[i]) {
                        reference_.wheels[i].p.z() = state.ground_z - .012;
                    } else if (!previous[i]) {
                        reference_.wheels[i] = {state.wheel_contact_W[i]};
                    }
                }
            }
        }
        if (time - start_time_ >= settle_duration && all_contact
            && (!(pace || turning_pair || trot) || (state.base_tilt_rad < .13 && state.com.v.norm() < .15))) {
            const auto profile = gaitProfile(reference_.pattern);
            if (reference_.pattern == GaitPattern::StandingPace && stance_setup_index_ < kLegCount) {
                ++stance_setup_index_;
            } else {
                step_index_ = (step_index_ + 1) % profile.step_support.size();
            }
            shift_corrections_ = 0;
            consecutive_exchanges_ = 0;
            pawup_done_ = commanded && reference_.pattern == GaitPattern::PawUp;
            reference_.phase = GaitPhase::Hold;
        } else if ((pace || turning_pair) && time - start_time_ > 1.55) {
            reference_.fault = "Pair touchdown did not settle.";
        }
    } else {
        const double elapsed = time - start_time_;
        const auto phase = reference_.phase;
        const double duration = phase_duration_s_;
        const bool wheel_legged = usesWheelLegged(reference_.pattern) && plan_->body_horizon.has_value();
        const bool driving = phase == GaitPhase::Roll && reference_.pattern == GaitPattern::Drive;
        const bool reversing = driving && (command.forward_mps * phase_command_.forward_mps < 0.0
                                           || command.yaw_rad_s * phase_command_.yaw_rad_s < 0.0);
        if (phase == GaitPhase::Swing) {
            updateSwing(elapsed, time, state, observed);
            if (wheel_legged && reference_.phase == GaitPhase::Touchdown) {
                if (commanded && requested == reference_.pattern && all_contact) {
                    step_index_ = (step_index_ + 1) % gaitProfile(reference_.pattern).step_support.size();
                    shift_corrections_ = 0;
                    start(GaitPhase::Shift, time, state, command);
                } else {
                    startBrake(time, &state);
                }
            }
            if (reference_.phase == GaitPhase::Touchdown && reference_.pattern == GaitPattern::Trot) {
                const auto profile = gaitProfile(reference_.pattern);
                const auto next_index = (step_index_ + 1) % profile.step_support.size();
                const auto pair = supportSegment(state.wheel_contact_W, profile.step_support[next_index]);
                const bool balanced = pair && state.base_tilt_rad < .095
                    && state.com.p.z() > nominal_com_height_W_ - .025
                    && std::abs(pair->normal.dot(state.com.p.head<2>() - pair->center)) < .029
                    && std::abs(pair->normal.dot(state.com.v.head<2>())) < .105;
                // An occasional four-contact recovery prevents lateral
                // momentum and contact-position errors from accumulating.
                const unsigned exchange_limit = 1u;
                if (commanded && command.yaw_rad_s == 0.0 && requested == reference_.pattern
                    && all_contact && balanced && consecutive_exchanges_ < exchange_limit) {
                    step_index_ = next_index;
                    ++consecutive_exchanges_;
                    start(GaitPhase::Swing, time, state, command);
                }
            }
        } else if ((driving && (!commanded || requested != reference_.pattern || reversing
                               || (!all_contact && elapsed >= duration + .045)))
                   || (elapsed < duration && (!commanded || requested == GaitPattern::Stance
                       || (wheel_legged && requested != reference_.pattern)))) {
            startBrake(time, wheel_legged ? &state : nullptr);
        } else if (driving && all_contact && (std::abs(command.forward_mps - phase_command_.forward_mps) > .035
                            || std::abs(command.yaw_rad_s - phase_command_.yaw_rad_s) > .090)) {
            start(GaitPhase::Roll, time, state, command);
        } else if (elapsed >= duration) {
            if (!commanded || requested == GaitPattern::Stance) {
                reference_.phase = GaitPhase::Hold;
                reference_.turn_in_progress = false;
                pivot_center_W_.reset();
                select(requested);
            } else if (all_contact && (phase == GaitPhase::Roll || requested != reference_.pattern)) {
                const bool new_gait = requested != reference_.pattern;
                select(requested);
                const auto next = new_gait || requested == GaitPattern::Drive
                    ? firstPhase(requested, command) : GaitPhase::Shift;
                start(next, time, state, command);
            } else if (all_contact && phase == GaitPhase::Shift) {
                if (readyToLift(state, plan_->gait.nextSupport(), reference_.pattern, plan_->gait.side_stepping)) {
                    // Use the same lateral swing leg that was unloaded during Shift.
                    auto swing_command = command;
                    swing_command.lateral_mps = phase_command_.lateral_mps;
                    start(GaitPhase::Swing, time, state, swing_command);
                } else if (elapsed > duration + (wheel_legged ? .28 : .6) && shift_corrections_ < 3
                           && (reference_.pattern == GaitPattern::StandingPace || reference_.pattern == GaitPattern::Trot
                               || wheel_legged || phase_command_.yaw_rad_s != 0.0 || phase_command_.lateral_mps != 0.0)) {
                    ++shift_corrections_;
                    start(GaitPhase::Shift, time, state, command);
                } else if (elapsed > duration + 0.9) {
                    reference_.fault = "CoM did not settle in the next support region.";
                }
            }
        }
    }

    if (reference_.fault.empty() && plan_ && plan_->body_horizon && commanded && requested == reference_.pattern
        && (reference_.phase == GaitPhase::Shift || reference_.phase == GaitPhase::Swing)) {
        refreshWheelLegged(time, state, command);
    }

    if (reference_.fault.empty() && (reference_.phase == GaitPhase::Roll
        || reference_.phase == GaitPhase::Shift || reference_.phase == GaitPhase::Swing
        || reference_.phase == GaitPhase::Brake)) {
        const double elapsed = elapsedInPlan(time);
        reference_.com = plan_->sampleCom(elapsed);
        const double rolling_extension = usesWheelLegged(reference_.pattern)
            && reference_.phase == GaitPhase::Shift && std::abs(phase_command_.yaw_rad_s) < .018
            ? std::max(0.0, time - start_time_ - phase_duration_s_) : 0.0;
        if (rolling_extension > 0.0) {
            const Vector3 forward = state.forward_W.normalized();
            reference_.com.p += rolling_extension * forward * forward.dot(reference_.com.v);
        }
        if ((reference_.pattern == GaitPattern::Trot || phase_command_.yaw_rad_s != 0.0)
            && reference_.phase == GaitPhase::Shift && time - start_time_ >= phase_duration_s_) {
            if (const auto pair = supportSegment(state.wheel_contact_W, plan_->gait.nextSupport())) {
                const double cross_track = pair->normal.dot(reference_.com.p.head<2>() - pair->center);
                reference_.com.p.head<2>() -= std::clamp(cross_track, -.055, .055) * pair->normal;
            }
        }
        for (std::size_t i = 0; i < kLegCount; ++i) {
            const bool wheel_landed = reference_.phase == GaitPhase::Swing
                && reference_.support[i] && !plan_->gait.support()[i];
            if (wheel_landed) {
                continue;
            }
            reference_.wheels[i] = plan_->wheels[i].sample(elapsed);
            if (rolling_extension > 0.0) {
                const Vector3 forward = state.forward_W.normalized();
                reference_.wheels[i].p += rolling_extension * forward * forward.dot(reference_.wheels[i].v);
            }
            if (reference_.phase != GaitPhase::Swing || reference_.support[i] || time - start_time_ <= phase_duration_s_) {
                continue;
            }
            const auto endpoint = reference_.wheels[i];
            TrajectoryPoint lowered = endpoint;
            const auto planned = plan_->gait.support();
            const double depth = std::count(planned.begin(), planned.end(), true) == 2 ? .045 : kMaxLowering;
            lowered.p -= depth * (state.terrain.valid ? state.terrain.normal_W : Vector3::UnitZ().eval());
            const QuinticSpline search(kTouchdownTimeout, endpoint, lowered);
            reference_.wheels[i] = search.sample(time - start_time_ - phase_duration_s_);
        }
    }
    return reference_;
}

}  // namespace wql
