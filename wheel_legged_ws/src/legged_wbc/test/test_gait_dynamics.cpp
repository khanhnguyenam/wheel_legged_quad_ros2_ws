#include "legged_interface/constraint/SupportSegment.hpp"
#include "legged_interface/initialization/ContactSequence.hpp"
#include "legged_interface/trajectory/CentroidalMpc.hpp"
#include "legged_interface/trajectory/WheelTrajectoryOptimizer.hpp"
#include "legged_wbc/QPSolver.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

namespace wql {
namespace {

const WheelPositions kFeet{Vector3(.33, -.22, 0.), Vector3(.33, .22, 0.),
                           Vector3(-.33, -.22, 0.), Vector3(-.33, .22, 0.)};
constexpr SupportMask kDiagonal{false, true, true, false};

TEST(GaitDynamics, ReferenceMasksMatchDiagonalLateralAndFlightModes)
{
    const auto standing = referenceContactSequence("standing_trot");
    ASSERT_EQ(standing.size(), 4);
    EXPECT_EQ(standing[0].support, kDiagonal);
    EXPECT_EQ(std::count(standing[1].support.begin(), standing[1].support.end(), true), 4);
    const auto pace = referenceContactSequence("pace");
    ASSERT_EQ(pace.size(), 4);
    EXPECT_EQ(pace[0].support, (SupportMask{false, true, false, true}));
    EXPECT_EQ(pace[1].support, SupportMask{});
    EXPECT_DOUBLE_EQ(pace[1].duration_s, .02);
    EXPECT_EQ(referenceContactSequence("dynamic_walk").size(), 6);
    EXPECT_EQ(referenceContactSequence("amble").size(), 4);
    EXPECT_EQ(referenceContactSequence("lindyhop").size(), 12);
    EXPECT_EQ(referenceContactSequence("skipping").size(), 8);
    EXPECT_TRUE(referenceContactSequence("unknown").empty());
}

TEST(GaitDynamics, SwingAcrossModeChangesKeepsOneTrajectoryUntilTouchdown)
{
    const auto walk = referenceContactSequence("dynamic_walk");
    const auto begin = wheelAirWindow(walk, 1, LegId::LeftFront);
    const auto continuation = wheelAirWindow(walk, 2, LegId::LeftFront);
    ASSERT_TRUE(begin);
    ASSERT_TRUE(continuation);
    EXPECT_NEAR(begin->elapsed_before_phase_s, 0., 1e-12);
    EXPECT_NEAR(begin->remaining_from_phase_s, .30, 1e-12);
    EXPECT_NEAR(continuation->elapsed_before_phase_s, .10, 1e-12);
    EXPECT_NEAR(continuation->remaining_from_phase_s, .20, 1e-12);

    const QpOasesSolver solver;
    WheelTrajectory trajectory;
    const Vector3 initial = kFeet[toIndex(LegId::LeftFront)];
    const auto status = optimizeSwingWheel(solver, initial, initial, Vector3::UnitX(),
        begin->remaining_from_phase_s, Eigen::Vector2d(.024, 0.), .018, 0., {}, trajectory);
    ASSERT_TRUE(status) << status.message;
    EXPECT_GT(trajectory.sample(continuation->elapsed_before_phase_s).p.z(), .01);
    EXPECT_NEAR(trajectory.sample(begin->remaining_from_phase_s).p.z(), 0., 1e-8);

    const auto flying = referenceContactSequence("flying_trot");
    const auto wrapped = wheelAirWindow(flying, 0, LegId::RightFront);
    ASSERT_TRUE(wrapped);
    EXPECT_NEAR(wrapped->elapsed_before_phase_s, .03, 1e-12);
    EXPECT_NEAR(wrapped->remaining_from_phase_s, .30, 1e-12);
    EXPECT_FALSE(wheelAirWindow(referenceContactSequence("pawup"), 0, LegId::LeftFront));
}

TEST(GaitDynamics, ProspectivePairUsesSegmentAndRejectsDegenerateGeometry)
{
    const auto segment = supportSegment(kFeet, kDiagonal);
    ASSERT_TRUE(segment);
    EXPECT_LT(segment->center.norm(), 1e-12);
    EXPECT_NEAR(segment->normal.dot(segment->tangent), 0., 1e-12);
    TrajectoryPoint com{Vector3(0., 0., .52)};
    EXPECT_TRUE(readyForPairLift(com, *segment));
    com.p.head<2>() += .022 * segment->normal;
    EXPECT_FALSE(readyForPairLift(com, *segment));
    auto collapsed = kFeet;
    collapsed[1] = collapsed[2];
    EXPECT_FALSE(supportSegment(collapsed, kDiagonal));
}

TEST(GaitDynamics, CentroidalTrotRespectsForceAbsenceAndFriction)
{
    const QpOasesSolver solver;
    const CentroidalState state{Vector3(0., 0., .52), Vector3::Zero(), Vector3::Zero(),
                                Vector3::Zero(), 4.0 * Matrix3::Identity(), 82.};
    const auto pattern = referenceContactSequence("trot");
    std::array<CentroidalKnot, 4> horizon;
    for (std::size_t k = 0; k < horizon.size(); ++k) {
        horizon[k] = {.075, pattern[k / 2].support, kFeet, {state.com}};
    }
    const auto result = solveCentroidalMpc(solver, state, horizon, .5);
    ASSERT_TRUE(result.status) << result.status.message;
    ASSERT_EQ(result.knots.size(), horizon.size());
    for (std::size_t k = 0; k < horizon.size(); ++k) {
        Vector3 total = Vector3::Zero();
        for (std::size_t i = 0; i < kLegCount; ++i) {
            const auto& f = result.knots[k].force_W[i];
            if (!horizon[k].contacts[i]) {
                EXPECT_TRUE(f.isZero(0.0));
            } else {
                EXPECT_GE(f.z(), -1e-8);
                EXPECT_LE(f.head<2>().norm(), .5 * f.z() + 1e-8);
            }
            total += f;
        }
        EXPECT_NEAR(total.z(), state.mass_kg * 9.81, 2.0);
        EXPECT_LT((result.knots[k].com.a - total / state.mass_kg + 9.81 * Vector3::UnitZ()).norm(),
                  1e-9);
    }
}

TEST(GaitDynamics, FlightIntegratesBallisticMotionAndZeroGroundForce)
{
    const QpOasesSolver solver;
    const CentroidalState state{Vector3(0., 0., .52), Vector3(.25, 0., .1962),
                                Vector3::Zero(), Vector3(0., 0., .15), Matrix3::Identity(), 82.};
    const std::array flight{CentroidalKnot{.02, {}, kFeet, {state.com}},
                            CentroidalKnot{.02, {}, kFeet, {state.com}}};
    const auto result = solveCentroidalMpc(solver, state, flight, .5);
    ASSERT_TRUE(result.status) << result.status.message;
    const auto& last = result.knots.back();
    for (const auto& f : last.force_W) {
        EXPECT_TRUE(f.isZero(0.0));
    }
    EXPECT_NEAR(last.com.p.x(), .01, 1e-9);
    EXPECT_NEAR(last.com.p.z(), .52, 1e-9);
    EXPECT_NEAR(last.com.v.z(), -.1962, 1e-9);
    EXPECT_NEAR(last.attitude_error_W.z(), .006, 1e-9);
}

TEST(GaitDynamics, FlyingTrotMpcPlansLandingAfterBallisticInterval)
{
    const QpOasesSolver solver;
    const CentroidalState state{Vector3(0., 0., .52), Vector3::Zero(),
                                Vector3::Zero(), Vector3::Zero(), Matrix3::Identity(), 82.};
    const auto gait = referenceContactSequence("flying_trot");
    const std::array horizon{
        CentroidalKnot{.12, gait[0].support, kFeet, {state.com}},
        CentroidalKnot{gait[1].duration_s, gait[1].support, kFeet, {state.com}},
        CentroidalKnot{.15, gait[2].support, kFeet, {state.com}},
    };
    const auto result = solveCentroidalMpc(solver, state, horizon, .5);
    ASSERT_TRUE(result.status) << result.status.message;
    EXPECT_NEAR(result.knots[1].com.a.z(), -9.81, 1e-10);
    EXPECT_LT(result.knots[1].com.v.z(), result.knots[0].com.v.z());
    EXPECT_GT(result.knots[2].com.v.z(), result.knots[1].com.v.z());
    EXPECT_GT(result.knots[2].force_W[0].z(), 0.0);
    EXPECT_GT(result.knots[2].force_W[3].z(), 0.0);
    EXPECT_TRUE(result.knots[2].force_W[1].isZero(0.0));
}


TEST(GaitDynamics, PredictionsPreserveContactMasksAcrossTheSourceGaits)
{
    const QpOasesSolver solver;
    const CentroidalState state{Vector3(0., 0., .52), Vector3::Zero(), Vector3::Zero(),
                                Vector3::Zero(), 4. * Matrix3::Identity(), 82.};
    for (const auto name : {"stance", "trot", "standing_trot", "flying_trot", "pace", "standing_pace",
                            "dynamic_walk", "static_walk", "amble", "lindyhop", "skipping", "pawup"}) {
        SCOPED_TRACE(name);
        std::vector<CentroidalKnot> horizon;
        for (const auto& mode : referenceContactSequence(name)) {
            const auto parts = static_cast<int>(std::ceil(mode.duration_s / .15));
            for (int k = 0; k < parts; ++k) {
                horizon.push_back({mode.duration_s / parts, mode.support, kFeet, {state.com}});
            }
        }
        const auto plan = solveCentroidalMpc(solver, state, horizon, .5);
        ASSERT_TRUE(plan.status) << plan.status.message;
        ASSERT_EQ(plan.knots.size(), horizon.size());
        for (std::size_t k = 0; k < horizon.size(); ++k) {
            EXPECT_TRUE(plan.knots[k].com.p.allFinite());
            for (std::size_t i = 0; i < kLegCount; ++i) {
                if (!horizon[k].contacts[i]) {
                    EXPECT_TRUE(plan.knots[k].force_W[i].isZero(0.0));
                }
            }
        }
    }
}

}  // namespace
}  // namespace wql
