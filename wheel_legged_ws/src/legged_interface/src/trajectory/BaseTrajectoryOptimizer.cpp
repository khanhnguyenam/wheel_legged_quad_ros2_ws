#include "legged_interface/trajectory/BaseTrajectoryOptimizer.hpp"

#include "legged_interface/cost/BaseTrajectoryCost.hpp"
#include "legged_interface/constraint/SupportSegment.hpp"

#include <algorithm>

namespace wql {
namespace {

constexpr int kIntervals = 24;

}  // namespace

QPResult optimizeBaseTrajectory(const QPSolver& solver, const LocomotionState& state, const GaitSchedule& gait,
                   const std::array<WheelTrajectory, kLegCount>& wheels, const Vector3& displacement,
                   const LocomotionParameters& params, QuinticSpline& trajectory,
                   const std::optional<PlanarArc>& turn)
{
    const double duration = gait.duration;
    // Prescribe the vertical trajectory and solve the horizontal coefficients.
    // Continuous drive carries the velocity in the arc. Its QP correction
    // has zero derivatives at the boundaries, so replans preserve that rate.
    auto start = state.com;
    start.v.z() = 0.0;
    if (turn && turn->continuous()) {
        start.v.setZero();
    }
    start.a.setZero();
    auto end = start.p;
    if (state.com_end_height_W) {
        end.z() = *state.com_end_height_W;
    }
    const AffineSpline spline(QuinticSpline(duration, start, {end}), {
        QuinticSpline(duration, {}, {Vector3::UnitX()}),
        QuinticSpline(duration, {}, {Vector3::UnitY()})});
    QPProblem qp(2);
    addBaseMotionCost(qp, spline, duration, displacement, params.base_cost, turn ? &*turn : nullptr);
    const auto phase_support = gait.support();
    const bool dynamic_support = gait.pattern == GaitPattern::Trot
        || (gait.pattern == GaitPattern::StandingPace
            && std::count(phase_support.begin(), phase_support.end(), true) == 2);
    if (gait.phase == GaitPhase::Swing && dynamic_support) {
        // The centroidal MPC can trade contact force, CoM acceleration and
        // angular momentum during the diagonal exchange.
        const auto result = solver.solve(qp);
        if (result) {
            trajectory = QuinticSpline(duration, start,
                {end + Vector3(result.x(0), result.x(1), 0.0)});
        }
        return result;
    }
    const double target_height = end.z() - state.ground_z;
    const auto mask = gait.support();
    const auto next = gait.nextSupport();
    const auto count = std::count(mask.begin(), mask.end(), true);
    const bool shift_to_pair = gait.phase == GaitPhase::Shift && std::count(next.begin(), next.end(), true) == 2;
    WheelPositions contacts;
    for (int k = 0; k <= kIntervals; ++k) {
        const double time = duration * k / kIntervals;
        auto sample = spline.sample(time);
        if (turn) {
            const auto correction = turn->baseOffset(time);
            sample.nominal.p += correction.p;
            sample.nominal.v += correction.v;
            sample.nominal.a += correction.a;
        }
        const double height = sample.nominal.p.z() - state.ground_z;
        if (height < .1 || 9.81 + sample.nominal.a.z() < 1.0) {
            return {SolveStatus::InvalidInput, {}, 0, 0, "Invalid prescribed CoM height trajectory."};
        }
        for (std::size_t i = 0; i < contacts.size(); ++i) {
            contacts[i] = wheels[i].sample(time).p;
        }
        if (count == 2) {
            const auto segment = supportSegment(contacts, mask);
            if (!segment) {
                return {SolveStatus::InvalidInput, {}, 0, 0, "Degenerate two-wheel support segment."};
            }
            // The finite B2W tire band provides a small transverse footprint.
            constrainZmpSegment(qp, sample, *segment, height, 0.014);
        } else {
            const auto polygon = supportPolygon(contacts, mask);
            if (!polygon.valid()) {
                return {SolveStatus::InvalidInput, {}, 0, 0, "Degenerate moving support polygon."};
            }
            // At lift-off the next support can lie along an edge of the
            // four-wheel hull. Use the tire footprint near that transition.
            const double margin = shift_to_pair
                ? std::lerp(params.support_margin_m, -0.014, std::clamp((time / duration - 0.45) / 0.5, 0.0, 1.0))
                : params.support_margin_m;
            constrainZmp(qp, sample, polygon, height, margin);
        }
    }
    if (shift_to_pair) {
        const auto segment = supportSegment(contacts, next);
        if (!segment) {
            return {SolveStatus::InvalidInput, {}, 0, 0, "Degenerate support pair after lift-off."};
        }
        constrainZmpSegment(qp, spline.sample(duration), *segment, target_height, 0.002);
    } else if (gait.phase == GaitPhase::Shift) {
        const auto polygon = supportPolygon(contacts, next);
        if (!polygon.valid()) {
            return {SolveStatus::InvalidInput, {}, 0, 0, "Degenerate support polygon after lift-off."};
        }
        const double margin = gait.side_stepping ? std::min(params.shift_margin_m, .043) : params.shift_margin_m;
        constrainZmp(qp, spline.sample(duration), polygon, target_height, margin);
    }
    const auto result = solver.solve(qp);
    if (result) {
        trajectory = QuinticSpline(duration, start, {end + Vector3(result.x(0), result.x(1), 0.0)});
    }
    return result;
}

}  // namespace wql
