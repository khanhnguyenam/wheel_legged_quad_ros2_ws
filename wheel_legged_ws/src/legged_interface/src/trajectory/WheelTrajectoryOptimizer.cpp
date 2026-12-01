#include "legged_interface/trajectory/WheelTrajectoryOptimizer.hpp"

#include "legged_interface/constraint/WheelWorkspaceConstraint.hpp"
#include "legged_interface/cost/WheelTrajectoryCost.hpp"

namespace wql {
namespace {

constexpr int kIntervals = 24;

QuinticSpline rollingSegment(double duration, const Vector3& origin, const Vector3& travel)
{
    // With rest at both ends, the quadratic velocity of wheel-legged, Eq. (3)
    // has one free coefficient: total travel along the rolling direction.
    const Vector3 initial_acceleration = 6.0 * travel / (duration * duration);
    return QuinticSpline(duration, {origin, Vector3::Zero(), initial_acceleration},
                         {origin + travel, Vector3::Zero(), -initial_acceleration});
}

std::array<QuinticSpline, 2> swingSplines(double half, const Vector3& start,
                                         const Vector3& end, double apex_z, bool pause)
{
    TrajectoryPoint apex;
    apex.p = (start + end) / 2.0;
    apex.p.z() = apex_z;
    if (!pause) {
        apex.v = (end - start) / (2.0 * half);
        apex.v.z() = 0.0;
    }
    return {QuinticSpline(half, {start}, apex), QuinticSpline(half, apex, {end})};
}

}  // namespace

QPResult optimizeRollingWheel(const QPSolver& solver, const Vector3& start, const Vector3& direction,
                           double duration, double velocity, WheelTrajectory& trajectory,
                           const WheelTrajectoryWeights& weights)
{
    // One longitudinal coefficient. Restricting the basis itself eliminates
    // lateral and normal displacement at every instant.
    const AffineSpline spline(rollingSegment(duration, start, Vector3::Zero()),
                              {rollingSegment(duration, Vector3::Zero(), direction)});
    QPProblem qp(1);
    addRollingCost(qp, spline, duration, direction, velocity, weights);
    constrainRollingTravel(qp, duration, velocity);
    const auto result = solver.solve(qp);
    if (result) {
        trajectory.first = rollingSegment(duration, start, result.x(0) * direction);
    }
    return result;
}

QPResult optimizeSwingWheel(const QPSolver& solver, const Vector3& start, const Vector3& end_nominal,
                         const Vector3& forward, double duration, const Eigen::Vector2d& desired_step,
                         double lateral_limit_m, double apex_hold_s,
                         const LocomotionParameters& params, WheelTrajectory& trajectory)
{
    const double half = (duration - apex_hold_s) / 2.0;
    const bool pause = apex_hold_s > 0.0;
    const Vector3 side = Vector3::UnitZ().cross(forward);
    const double floor = end_nominal.z();
    const auto nominal = swingSplines(half, start, end_nominal, floor, pause);
    const auto x = swingSplines(half, Vector3::Zero(), forward, 0.0, pause);
    const auto y = swingSplines(half, Vector3::Zero(), side, 0.0, pause);
    const auto z = swingSplines(half, Vector3::Zero(), Vector3::Zero(), 1.0, pause);
    QPProblem qp(3);
    addSwingTargetCost(qp, desired_step, params.swing_height_m, params.wheel_cost);
    constrainSwingTarget(qp, params.min_swing_height_m, lateral_limit_m);
    for (std::size_t i = 0; i < nominal.size(); ++i) {
        const AffineSpline spline(nominal[i], {x[i], y[i], z[i]});
        addSwingSmoothnessCost(qp, spline, half, params.wheel_cost);
        for (int k = 1; k <= kIntervals; ++k) {
            constrainSwingWorkspace(qp, spline.sample(half * k / kIntervals), start, floor);
        }
    }
    const auto result = solver.solve(qp);
    if (result) {
        const auto solved = swingSplines(half, start,
            end_nominal + result.x(0) * forward + result.x(1) * side, floor + result.x(2), pause);
        trajectory = {solved[0], solved[1], true, apex_hold_s};
    }
    return result;
}

TrajectoryPoint WheelTrajectory::sample(double time) const
{
    if (motion_horizon) {
        return motion_horizon->sample(time);
    }
    if (rolling_arc) {
        return rolling_arc->point(arc_start_W, time);
    }
    if (!airborne && time > first.duration()) {
        return {first.sample(first.duration()).p};
    }
    return airborne && time > first.duration() + apex_hold_s
        ? second.sample(time - first.duration() - apex_hold_s) : first.sample(time);
}

}  // namespace wql
