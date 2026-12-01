#include "legged_interface/WheelLeggedInterface.hpp"
#include "legged_wbc/QPSolver.hpp"

#include <gtest/gtest.h>

namespace wql {
namespace {

TEST(WheelLeggedTrajectory, WheelContactAndSwingKeepRequiredJunctionDerivatives)
{
    const QpOasesSolver solver;
    const std::array segments{WheelMotionSegment{.5, true, false}, WheelMotionSegment{.4, false, true},
        WheelMotionSegment{.4, false, false}, WheelMotionSegment{.5, true, false}};
    const PlanarCommand velocity{.075, .14};
    const PlanarArc body(1.8, Vector3(0., 0., .53), Vector3::UnitX(), velocity, Vector3::Zero(), velocity);
    WheelMotionRequest request;
    request.segments = segments;
    request.initial.p = Vector3(.32, -.25, 0.);
    request.initial.v = .07 * Vector3::UnitX();
    request.neutral_W = request.initial.p;
    request.body = &body;
    request.yaw_rate_rad_s = velocity.yaw_rad_s;
    WheelMotionSpline path;
    const auto result = optimizeWheelHorizon(solver, request, {}, path);
    ASSERT_TRUE(result) << result.message;
    EXPECT_NEAR(path.sample(0.).v.x(), .07, 1e-8);
    for (const double t : {.5, .9, 1.3}) {
        const auto before = path.sample(t - 1e-7);
        const auto after = path.sample(t + 1e-7);
        EXPECT_LT((before.p - after.p).norm(), 1e-6);
        EXPECT_LT((before.v - after.v).norm(), 1e-5);
        if (t == .9) {
            EXPECT_LT((before.a - after.a).norm(), 1e-5);
        }
    }
    EXPECT_GT(path.sample(.9).p.z(), .041 - 1e-8);
    EXPECT_GT((path.sample(1.3).p - path.sample(.5).p).head<2>().norm(), .025);
    for (const double t : {.1, .3, 1.4, 1.7}) {
        const auto value = path.sample(t);
        const auto direction = Eigen::AngleAxisd(.14 * t, Vector3::UnitZ()) * Vector3::UnitX();
        EXPECT_NEAR(value.p.z(), 0., 1e-8);
        EXPECT_LT(value.v.cross(direction).norm(), 1e-9);
        const auto left = path.sample(t - 1e-5);
        const auto right = path.sample(t + 1e-5);
        EXPECT_LT(((right.p - left.p) / 2e-5 - value.v).norm(), 1e-8);
        EXPECT_LT(((right.v - left.v) / 2e-5 - value.a).norm(), 1e-8);
    }
}

TEST(WheelLeggedTrajectory, GravitoInertialZmpIncludesAngularMomentumAndTerrainNormal)
{
    BodyMotionSample body;
    body.com.p = Vector3(.10, -.17, .52);
    body.com.a.x() = .4;
    body.attitude.a.y() = .8;
    const Matrix3 inertia = Vector3(4., 5., 3.).asDiagonal();
    const auto point = gravitoInertialZmp(body, Vector3::Zero(), Vector3::UnitZ(), inertia, 50.);
    ASSERT_TRUE(point);
    EXPECT_NEAR(point->x(), .10 - .52 * .4 / 9.81 - 5. * .8 / (50. * 9.81), 1e-10);
    EXPECT_NEAR(point->y(), -.17, 1e-10);
    const Vector3 normal = Vector3(-.18, .07, 1.).normalized();
    const Vector3 origin(0., 0., -.04);
    body.com.a.setZero();
    body.attitude.a.setZero();
    const auto slope = gravitoInertialZmp(body, origin, normal, inertia, 50.);
    ASSERT_TRUE(slope);
    EXPECT_NEAR(normal.dot(*slope - origin), 0., 1e-9);
    EXPECT_LT((slope->head<2>() - body.com.p.head<2>()).norm(), 1e-9);
}

TEST(WheelLeggedTrajectory, PlannerPreviewsTransferSwingAndTouchdown)
{
    const QpOasesSolver solver;
    const WheelLeggedInterface planner(solver, {});
    LocomotionState state;
    state.com.p = Vector3(0., 0., .52);
    state.mass_kg = 55.;
    state.inertia_B = Vector3(4., 5., 3.).asDiagonal();
    state.wheel_contact_W = {Vector3(.34, -.23, 0.), Vector3(.34, .23, 0.),
        Vector3(-.34, -.23, 0.), Vector3(-.34, .23, 0.)};
    state.rolling_direction_W.fill(Vector3::UnitX());
    const SupportMask tripod{false, true, true, true};
    const GaitSchedule gait{GaitPhase::Shift, LegId::RightFront, 1.05, GaitPattern::WheelLeggedWalk, tripod};
    const auto plan = planner.plan(state, gait, {.06, .13});
    ASSERT_TRUE(plan.status) << plan.status.message;
    ASSERT_TRUE(plan.body_horizon);
    ASSERT_EQ(plan.body_horizon->segments.size(), 3u);
    EXPECT_NEAR(plan.sampleCom(0.0).p.x(), state.com.p.x(), 1e-9);
    EXPECT_NEAR(plan.heading(0.0).rate_rad_s, 0.0, 1e-9);
    EXPECT_NEAR(plan.heading(gait.duration).rate_rad_s, .13, 1e-8);
    const double swing_middle = gait.duration + gaitProfile(gait.pattern).swing_s / 2.0;
    EXPECT_GT(plan.wheels[0].sample(swing_middle).p.z(), .04);
    for (size_t i = 1; i < kLegCount; ++i) {
        EXPECT_NEAR(plan.wheels[i].sample(swing_middle).p.z(), 0., 1e-8);
        EXPECT_GT(plan.wheels[i].sample(swing_middle).v.norm(), .01);
    }
}

}  // namespace
}  // namespace wql
