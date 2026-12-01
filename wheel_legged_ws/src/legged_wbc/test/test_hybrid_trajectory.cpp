#include "legged_interface/WheelLeggedInterface.hpp"
#include "legged_wbc/QPSolver.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace wql {
namespace {

LocomotionState standingState()
{
    LocomotionState state;
    state.com.p = Vector3(0., 0., 0.52);
    state.wheel_contact_W = {Vector3(0.36, -0.24, 0.), Vector3(0.36, 0.24, 0.),
                            Vector3(-0.36, -0.24, 0.), Vector3(-0.36, 0.24, 0.)};
    state.rolling_direction_W.fill(Vector3::UnitX());
    return state;
}

TEST(HybridTrajectory, QuinticMatchesNonzeroEndpointDerivatives)
{
    const TrajectoryPoint begin{Vector3(1., 2., 3.), Vector3(4., 5., 6.), Vector3(.1, .2, .3)};
    const TrajectoryPoint end{Vector3(4., 9., -2.), Vector3(3., -2., 1.), Vector3(.7, -.3, 1.)};
    const QuinticSpline spline(.64, begin, end);
    const auto a = spline.sample(0.);
    const auto b = spline.sample(.64);
    EXPECT_TRUE(a.p.isApprox(begin.p, 1e-12));
    EXPECT_TRUE(a.v.isApprox(begin.v, 1e-12));
    EXPECT_TRUE(a.a.isApprox(begin.a, 1e-12));
    EXPECT_TRUE(b.p.isApprox(end.p, 1e-12));
    EXPECT_TRUE(b.v.isApprox(end.v, 1e-12));
    EXPECT_TRUE(b.a.isApprox(end.a, 1e-12));
}

TEST(HybridTrajectory, SupportHullRejectsDegeneratePointsAndOrdersEdges)
{
    auto state = standingState();
    const auto hull = supportPolygon(state.wheel_contact_W, {true, true, true, true});
    ASSERT_TRUE(hull.valid());
    EXPECT_EQ(hull.offset.size(), 4);
    EXPECT_LT((-hull.offset).maxCoeff(), 0.0);
    EXPECT_GT((hull.outward * Eigen::Vector2d(.5, 0.) - hull.offset).maxCoeff(), 0.0);
    EXPECT_FALSE(supportPolygon(state.wheel_contact_W, {true, true, false, false}).valid());
    for (auto& wheel : state.wheel_contact_W) {
        wheel.y() = 0.;
    }
    EXPECT_FALSE(supportPolygon(state.wheel_contact_W, {true, true, true, true}).valid());
}

TEST(HybridTrajectory, RollUsesWheelDirectionAndCommandSign)
{
    const QpOasesSolver solver;
    const WheelLeggedInterface interface(solver, {});
    auto state = standingState();
    state.rolling_direction_W.fill(Vector3(.96, .28, 0.));
    for (const double speed : {-0.065, 0.0, 0.065}) {
        const auto plan = interface.plan(state, {GaitPhase::Roll, LegId::RightFront, 1.25}, speed);
        ASSERT_TRUE(plan.status) << plan.status.message;
        for (std::size_t i = 0; i < kLegCount; ++i) {
            EXPECT_FALSE(plan.wheels[i].airborne);
            const auto sample = plan.wheels[i].sample(.70);
            const auto direction = state.rolling_direction_W[i];
            EXPECT_LT(sample.v.cross(direction).norm(), 1e-10);
            EXPECT_LT(std::abs(sample.p.z()), 1e-10);
            if (speed == 0.0) {
                EXPECT_LT(sample.v.norm(), 1e-10);
            } else {
                EXPECT_GT(std::copysign(1., speed) * sample.v.dot(direction), .01);
            }
        }
    }
}

TEST(HybridTrajectory, ShiftAndSwingMaintainMovingZmpAndC2Clearance)
{
    const QpOasesSolver solver;
    const LocomotionParameters parameters;
    const WheelLeggedInterface interface(solver, parameters);
    auto state = standingState();
    constexpr auto leg = LegId::RightFront;
    const auto shift = interface.plan(state, {GaitPhase::Shift, leg, 1.4}, .075);
    ASSERT_TRUE(shift.status) << shift.status.message;
    state.com = shift.com.sample(1.4);
    const auto before_liftoff = supportPolygon(state.wheel_contact_W, shift.gait.nextSupport());
    EXPECT_LE((before_liftoff.outward * state.com.p.head<2>() - before_liftoff.offset).maxCoeff(),
              -parameters.shift_margin_m + 1e-7);

    const auto plan = interface.plan(state, {GaitPhase::Swing, leg, .9}, .075);
    ASSERT_TRUE(plan.status) << plan.status.message;
    const auto& wheel = plan.wheels[toIndex(leg)];
    ASSERT_TRUE(wheel.airborne);
    EXPECT_FALSE(plan.gait.support()[toIndex(leg)]);
    const auto apex = wheel.sample(.45);
    EXPECT_GE(apex.p.z(), parameters.min_swing_height_m - 1e-10);
    EXPECT_NEAR(apex.v.z(), 0., 1e-10);
    EXPECT_LT((wheel.first.sample(.45).a - wheel.second.sample(0.).a).norm(), 1e-10);
    EXPECT_NEAR(wheel.sample(.90).p.z(), state.ground_z, 1e-10);
    EXPECT_GT(wheel.sample(.90).p.x() - wheel.sample(0.).p.x(), .04);
    for (int i = 0; i <= 100; ++i) {
        const double time = .9 * i / 100.;
        WheelPositions contacts;
        for (std::size_t j = 0; j < kLegCount; ++j) {
            contacts[j] = plan.wheels[j].sample(time).p;
        }
        const auto polygon = supportPolygon(contacts, plan.gait.support());
        const auto com = plan.com.sample(time);
        const Vector3 zmp = com.p - (state.com.p.z() / 9.81) * com.a;
        EXPECT_LT((polygon.outward * zmp.head<2>() - polygon.offset).maxCoeff(), -0.01);
        EXPECT_NEAR(contacts[1].y(), state.wheel_contact_W[1].y(), 1e-10);
    }
    EXPECT_GT(plan.wheels[1].sample(.90).p.x() - state.wheel_contact_W[1].x(), .015);

    const auto in_place = interface.plan(state, {GaitPhase::Swing, leg, .9}, 0.0);
    ASSERT_TRUE(in_place.status) << in_place.status.message;
    EXPECT_NEAR(in_place.wheels[toIndex(leg)].sample(.9).p.x(),
                state.wheel_contact_W[toIndex(leg)].x(), 1e-9);
    EXPECT_FALSE(interface.plan(state, {GaitPhase::Swing, leg, .9, GaitPattern::Drive}, .08).status);

}

TEST(HybridTrajectory, InvalidStateAndImpossibleStartingZmpFailExplicitly)
{
    const QpOasesSolver solver;
    const WheelLeggedInterface interface(solver, {});
    const GaitSchedule roll{GaitPhase::Roll, LegId::RightFront, 1.25};
    auto state = standingState();
    state.com.p.x() = 2.;
    EXPECT_EQ(interface.plan(state, roll, .08).status.status, SolveStatus::Infeasible);
    state.com.p.x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(interface.plan(state, roll, .08).status.status, SolveStatus::InvalidInput);
    EXPECT_EQ(nextCrawlLeg(nextCrawlLeg(nextCrawlLeg(nextCrawlLeg(roll.swing_leg)))), roll.swing_leg);
}

}  // namespace
}  // namespace wql
