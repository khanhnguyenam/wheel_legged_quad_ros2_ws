#include "legged_interface/WheelLeggedInterface.hpp"
#include "legged_interface/trajectory/WheelTrajectoryOptimizer.hpp"
#include "legged_wbc/WholeBodyController.hpp"
#include "legged_interface/SyntheticRobotModel.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace wql {
namespace {

LocomotionState flatState()
{
    LocomotionState state;
    state.com.p = Vector3(0., 0., .52);
    state.wheel_contact_W = {Vector3(.33, -.24, 0.), Vector3(.33, .24, 0.),
                            Vector3(-.33, -.24, 0.), Vector3(-.33, .24, 0.)};
    state.rolling_direction_W.fill(Vector3::UnitX());
    return state;
}

TEST(PlanarArc, InPlaceUsesOppositeLongitudinalSpeeds)
{
    const auto state = flatState();
    for (const double yaw : {-.24, .24}) {
        const PlanarArc arc(1.25, state.com.p, state.forward_W, {0., yaw});
        EXPECT_LT((arc.center(.45).p - state.com.p).norm(), 1e-12);
        const TrajectoryPoint right = arc.point(state.wheel_contact_W[0], .45);
        const TrajectoryPoint left = arc.point(state.wheel_contact_W[1], .45);
        const auto heading = arc.heading(.45);
        const Vector3 forward = Eigen::AngleAxisd(heading.angle_rad, Vector3::UnitZ()) * Vector3::UnitX();
        EXPECT_GT(std::copysign(1., yaw) * forward.dot(right.v), .04);
        EXPECT_LT(std::copysign(1., yaw) * forward.dot(left.v), -.04);
        EXPECT_NEAR(arc.heading(1.25).angle_rad, 1.25 * yaw, 1e-12);
        EXPECT_NEAR(arc.heading(1.25).rate_rad_s, 0.0, 1e-12);
    }
}

TEST(PlanarArc, VelocityAndAccelerationMatchDerivativesAndZeroYawLimit)
{
    const Vector3 center(.8, -.3, .52);
    const Vector3 contact(1.12, -.48, 0.);
    const Vector3 forward(.3, .4, 0.);
    for (const double yaw : {-.29, 0., 1e-10, .29}) {
        const PlanarArc arc(1.2, center, forward, {.075, yaw});
        const auto sample = arc.point(contact, .45);
        constexpr double step = 1e-5;
        const auto left = arc.point(contact, .45 - step);
        const auto right = arc.point(contact, .45 + step);
        EXPECT_LT(((right.p - left.p) / (2. * step) - sample.v).norm(), 1e-8);
        EXPECT_LT(((right.v - left.v) / (2. * step) - sample.a).norm(), 1e-8);
        EXPECT_NEAR(sample.p.z(), 0., 1e-12);
        if (std::abs(yaw) < 1e-8) {
            EXPECT_LT((arc.center(1.2).p - center - .09 * forward.normalized()).norm(), 1e-10);
        }
    }
}

TEST(PlanarArc, PivotReanchorsTheWholeFootprintWithoutChangingYaw)
{
    const auto state = flatState();
    const Vector3 correction(.025, -.017, 0.);
    const PlanarArc corrected(1.25, state.com.p, state.forward_W, {0., .24}, correction);
    const PlanarArc uncorrected(1.25, state.com.p, state.forward_W, {0., .24});
    EXPECT_LT((corrected.center(0.).p - state.com.p).norm(), 1e-12);
    EXPECT_LT((corrected.center(1.25).p - state.com.p - correction).norm(), 1e-12);
    EXPECT_NEAR(corrected.heading(1.25).angle_rad, uncorrected.heading(1.25).angle_rad, 1e-12);
    for (const auto& contact : state.wheel_contact_W) {
        const auto a = corrected.point(contact, 1.25);
        const auto b = uncorrected.point(contact, 1.25);
        EXPECT_LT((a.p - b.p - correction).norm(), 1e-12);
    }
}

TEST(PlanarArc, ReplanningPreservesLinearAndAngularRates)
{
    constexpr double duration = .65;
    const auto state = flatState();
    const PlanarCommand straight{.18, 0.0};
    const PlanarCommand turning{.12, .48};
    const PlanarArc transition(duration, state.com.p, state.forward_W, turning, Vector3::Zero(), straight);
    const auto start = transition.twist(0.0);
    EXPECT_NEAR(start.forward_mps, straight.forward_mps, 1e-12);
    EXPECT_NEAR(start.yaw_rad_s, straight.yaw_rad_s, 1e-12);
    const auto mid = transition.twist(.5 * duration);
    EXPECT_NEAR(mid.forward_mps, .25 * straight.forward_mps + .75 * turning.forward_mps, 1e-12);
    EXPECT_NEAR(mid.yaw_rad_s, .75 * turning.yaw_rad_s, 1e-12);
    const auto heading = transition.heading(duration);
    const auto end = transition.center(duration);
    const Vector3 forward = Eigen::AngleAxisd(heading.angle_rad, Vector3::UnitZ()) * state.forward_W;
    const PlanarArc cruise(1.25, end.p, forward, turning, Vector3::Zero(), transition.twist(duration));
    for (const double t : {0.0, .33, cruise.duration()}) {
        EXPECT_NEAR(cruise.twist(t).forward_mps, turning.forward_mps, 1e-12);
        EXPECT_NEAR(cruise.twist(t).yaw_rad_s, turning.yaw_rad_s, 1e-12);
    }
    EXPECT_LT((end.v - cruise.center(0.0).v).norm(), 1e-10);
    EXPECT_LT((end.a - cruise.center(0.0).a).norm(), 1e-10);
    constexpr double step = 1e-5;
    const auto a = transition.center(.45 - step);
    const auto b = transition.center(.45 + step);
    EXPECT_LT(((b.p - a.p) / (2.0 * step) - transition.center(.45).v).norm(), 1e-8);
}

TEST(PlanarCommand, CruiseCarriesNominalVelocityThroughTheBaseQp)
{
    const QpOasesSolver solver;
    const WheelLeggedInterface interface(solver, {});
    auto state = flatState();
    const PlanarCommand command{.50, 0.0};
    state.drive_initial_twist = command;
    const auto plan = interface.plan(state, {GaitPhase::Roll, LegId::RightFront, 1.25, GaitPattern::Drive}, command);
    ASSERT_TRUE(plan.status) << plan.status.message;
    EXPECT_NEAR(plan.sampleCom(0.0).v.x(), command.forward_mps, 1e-10);
    EXPECT_NEAR(plan.sampleCom(1.25).v.x(), command.forward_mps, 1e-10);
    for (const auto& wheel : plan.wheels) {
        EXPECT_NEAR(wheel.sample(0.0).v.x(), command.forward_mps, 1e-10);
        EXPECT_NEAR(wheel.sample(1.25).v.x(), command.forward_mps, 1e-10);
        EXPECT_NEAR(wheel.sample(.5).v.y(), 0.0, 1e-10);
    }
}

TEST(PlanarCommand, StraightSupportQpUsesQuadraticLongitudinalVelocity)
{
    const QpOasesSolver solver;
    const Vector3 origin(.4, -.5, 0.0);
    const Vector3 tangent = Vector3(1.0, -1.0, 0.0).normalized();
    constexpr double duration = .9;
    WheelTrajectory trajectory;
    const auto result = optimizeRollingWheel(solver, origin, tangent, duration, .065, trajectory, {});
    ASSERT_TRUE(result) << result.message;
    const double travel = tangent.dot(trajectory.sample(duration).p - origin);
    ASSERT_GT(travel, .045);
    for (const double u : {0.0, .25, .5, .75, 1.0}) {
        const auto sample = trajectory.sample(duration * u);
        EXPECT_LT((sample.v - 6.0 * travel / duration * u * (1.0 - u) * tangent).norm(), 1e-10);
    }
    EXPECT_TRUE(trajectory.sample(duration + .01).a.isZero());
}

TEST(PlanarCommand, DriveSolvesWithRotatingSupportAndBoundedYaw)
{
    const QpOasesSolver solver;
    const LocomotionParameters params;
    const WheelLeggedInterface interface(solver, params);
    const auto state = flatState();
    const GaitSchedule drive{GaitPhase::Roll, LegId::RightFront, 1.25, GaitPattern::Drive};
    const auto plan = interface.plan(state, drive, {.065, .7});
    ASSERT_TRUE(plan.status) << plan.status.message;
    ASSERT_TRUE(plan.turn);
    EXPECT_NEAR(plan.heading(1.25).angle_rad, 1.25 * params.yaw_rate_limit, 1e-12);
    EXPECT_GT(plan.sampleCom(1.25).p.y(), 0.0);
    for (int i = 0; i <= 24; ++i) {
        const double time = 1.25 * i / 24.;
        WheelPositions positions;
        for (std::size_t k = 0; k < kLegCount; ++k) {
            positions[k] = plan.wheels[k].sample(time).p;
        }
        const auto region = supportPolygon(positions, drive.support());
        ASSERT_TRUE(region.valid());
        const auto com = plan.sampleCom(time);
        const auto zmp = (com.p - .52 / 9.81 * com.a).head<2>().eval();
        EXPECT_LE((region.outward * zmp - region.offset).maxCoeff(),
                  -params.support_margin_m + 1e-8);
    }
    EXPECT_EQ(interface.plan(state, drive, {0.0, std::numeric_limits<double>::quiet_NaN()}).status.status,
              SolveStatus::InvalidInput);
}

TEST(PlanarCommand, HybridTurnsWhileKeepingAirAndSupportDistinct)
{
    const QpOasesSolver solver;
    const WheelLeggedInterface interface(solver, {});
    auto state = flatState();
    const auto shift = interface.plan(state, {GaitPhase::Shift, LegId::RightFront, 1.4}, {.06, .16});
    ASSERT_TRUE(shift.status) << shift.status.message;
    EXPECT_FALSE(shift.turn);
    state.com = shift.sampleCom(1.4);

    const auto swing = interface.plan(state, {GaitPhase::Swing, LegId::RightFront, .9}, {.06, .16});
    ASSERT_TRUE(swing.status) << swing.status.message;
    ASSERT_TRUE(swing.turn);
    EXPECT_GT(swing.wheels[0].sample(.45).p.z(), .04);
    EXPECT_LT(std::abs(swing.wheels[0].sample(.9).p.z()), 1e-10);
    EXPECT_FALSE(swing.wheels[0].rolling_arc);
    for (std::size_t i = 1; i < kLegCount; ++i) {
        ASSERT_TRUE(swing.wheels[i].rolling_arc);
        EXPECT_NEAR(swing.wheels[i].sample(.67).p.z(), 0., 1e-10);
    }
    EXPECT_NEAR(swing.heading(.9).angle_rad, .9 * .16, 1e-12);
}

TEST(PlanarCommand, PairGaitRotatesWithFourContactsAndHoldsHeadingInSwing)
{
    const QpOasesSolver solver;
    const WheelLeggedInterface interface(solver, {});
    auto state = flatState();
    const SupportMask pair{false, true, true, false};
    const auto turn = interface.plan(state,
        {GaitPhase::Roll, LegId::RightFront, 1.25, GaitPattern::StandingTrot, pair}, {.07, .18});
    ASSERT_TRUE(turn.status) << turn.status.message;
    EXPECT_NEAR(turn.heading(1.25).angle_rad, 1.25 * .14, 1e-12);
    EXPECT_LT((turn.sampleCom(1.25).p - state.com.p).norm(), 1e-12);
    const auto step = interface.plan(state,
        {GaitPhase::Swing, LegId::RightFront, .88, GaitPattern::StandingTrot, pair}, {.07, .18});
    ASSERT_TRUE(step.status) << step.status.message;
    EXPECT_FALSE(step.turn);
    EXPECT_TRUE(step.wheels[0].airborne);
    EXPECT_TRUE(step.wheels[3].airborne);
    EXPECT_EQ(step.gait.support(), pair);
}

TEST(PlanarCommand, TrotPlacesBothSwingWheelsAheadInTheCommandedDirection)
{
    const QpOasesSolver solver;
    LocomotionParameters params;
    params.trot_reverse_speed_limit = params.trot_speed_limit;
    const WheelLeggedInterface interface(solver, params);
    const SupportMask support{false, true, true, false};
    const GaitSchedule gait{GaitPhase::Swing, LegId::RightFront, .65, GaitPattern::Trot, support};
    for (const double sign : {-1.0, 1.0}) {
        auto state = flatState();
        state.neutral_wheel_offset_W = state.wheel_contact_W;
        for (std::size_t i = 0; i < kLegCount; ++i) {
            (*state.neutral_wheel_offset_W)[i] -= state.com.p;
            if (!support[i]) {
                state.wheel_contact_W[i].x() += .075 * sign;
            }
        }
        const auto plan = interface.plan(state, gait, {.075 * sign, 0.0});
        ASSERT_TRUE(plan.status) << plan.status.message;
        for (std::size_t i = 0; i < kLegCount; ++i) {
            const auto& wheel = plan.wheels[i];
            if (support[i]) {
                EXPECT_LT((wheel.sample(gait.duration).p - state.wheel_contact_W[i]).norm(), 1e-10);
            } else {
                EXPECT_GT(sign * (wheel.sample(gait.duration).p.x() - state.wheel_contact_W[i].x()), .027);
                EXPECT_GT(wheel.sample(.5 * gait.duration).p.z(), .04);
                EXPECT_NEAR(wheel.sample(gait.duration).p.z(), 0.0, 1e-10);
            }
        }
    }
}

TEST(PlanarCommand, WbcAllowsOnlyLateralSlipDuringACommandedTurn)
{
    const QpOasesSolver solver;
    const SyntheticRobotModel robot;
    GeneralizedState state;
    state.p_WB.z() = .61;
    state.omega_B.z() = .1;
    state.q_joint = VectorX::Zero(16);
    state.dq_joint = VectorX::Zero(16);
    for (int i = 0; i < 16; i += 4) {
        state.q_joint(i + 1) = .8;
        state.q_joint(i + 2) = -1.6;
    }
    const auto model = robot.evaluate(state);
    ASSERT_TRUE(model);
    WbcParameters params;
    params.torque_limits_nm = VectorX::Constant(16, 200.0);
    const WholeBodyController controller(params, solver);
    WbcReference ref;
    ref.planned_support.fill(true);
    ref.allow_lateral_slip = true;
    ref.base_angular_acceleration_B.z() = .22;
    const Plane floor{Vector3::Zero(), Vector3::UnitZ(), true};
    const auto output = controller.solve(model.data, floor, ref);
    ASSERT_TRUE(output.status) << output.status.message;
    const auto v = state.velocity();
    for (std::size_t i = 0; i < kLegCount; ++i) {
        const auto wheel = buildWbcWheelGeometry(model.data, floor, static_cast<LegId>(i), .11);
        const Vector3 material_acceleration = wheel.C.J_W * output.udot + wheel.C.Jdot_u_W
            - wheel.rolling_acceleration_W;
        EXPECT_NEAR(wheel.frame.R_WC.col(0).dot(material_acceleration)
            + wheel.longitudinal_direction_rate_W.dot(wheel.C.J_W * v), 0., 1e-8);
        EXPECT_NEAR(wheel.frame.R_WC.col(2).dot(material_acceleration), 0., 1e-8);
    }
    EXPECT_LT(output.dynamics_residual, 1e-8);
    EXPECT_GT(output.udot(5), .06);
}

}  // namespace
}  // namespace wql
