#include "legged_wbc/WholeBodyController.hpp"
#include "legged_interface/PinocchioRobotModel.hpp"
#include "legged_interface/SyntheticRobotModel.hpp"
#include <gtest/gtest.h>

#include <cmath>

namespace wql {
namespace {

TEST(Optimization, SolvesLeastSquaresWithEqualityAndInequality)
{
    QpOasesSolver solver;
    QPProblem problem(2);
    problem.addLeastSquares(MatrixX::Identity(2, 2), VectorX::Constant(2, 3.0));
    problem.Aeq = Eigen::RowVector2d(1, 1);
    problem.beq = VectorX::Constant(1, 3);
    problem.Aineq = Eigen::RowVector2d(1, 0);
    problem.bineq = VectorX::Constant(1, 1);
    const auto solved = solver.solve(problem);
    ASSERT_TRUE(solved) << solved.message;
    EXPECT_NEAR(solved.x(0), 1.0, 1e-7);
    EXPECT_NEAR(solved.x(1), 2.0, 1e-7);
    EXPECT_LT(solved.equality_residual, 1e-7);
    EXPECT_LT(solved.inequality_violation, 1e-7);
}

TEST(Optimization, RejectsInvalidDimensionsAsymmetricNonconvexAndInfeasible)
{
    const QpOasesSolver solver;
    QPProblem problem(2);
    problem.Aeq.resize(1, 3);
    EXPECT_EQ(solver.solve(problem).status, SolveStatus::InvalidInput);
    problem.Aeq.resize(0, 2);
    problem.Q(0, 1) = 1.0;
    EXPECT_EQ(solver.solve(problem).status, SolveStatus::InvalidInput);
    problem.Q = -MatrixX::Identity(2, 2);
    EXPECT_EQ(solver.solve(problem).status, SolveStatus::InvalidInput);

    problem.Q.setIdentity();
    problem.Aineq.resize(2, 2);
    problem.Aineq << 1.0, 0.0, -1.0, 0.0;
    problem.bineq = VectorX::Constant(2, -1.0);
    const auto infeasible = solver.solve(problem);
    EXPECT_EQ(infeasible.status, SolveStatus::Infeasible) << infeasible.message;
    EXPECT_EQ(infeasible.x.size(), 0);
}

TEST(Optimization, LowerPriorityPreservesAchievedTrackingUnderHardLimits)
{
    const QpOasesSolver solver;
    const HierarchicalQPSolver cascade(solver);
    QPProblem hard(2);
    hard.Aineq = Eigen::RowVector2d(1, 0);
    hard.bineq = VectorX::Constant(1, 1.0);
    const std::array levels{
        TrackingTask{Eigen::RowVector2d(1, 0), VectorX::Constant(1, 2.0)},
        TrackingTask{MatrixX::Identity(2, 2), Eigen::Vector2d(-100, 4)}};
    const auto result = cascade.solve(hard, levels);
    ASSERT_TRUE(result.solution) << result.solution.message;
    EXPECT_NEAR(result.solution.x(0), 1, 1e-7);
    EXPECT_NEAR(result.solution.x(1), 4, 1e-7);
    EXPECT_NEAR(result.level_residuals[0], 1, 1e-7);
}

TEST(Optimization, FinalRefinementFailureRetainsFeasibleTracking)
{
    class FinalRefinementFails final : public QPSolver {
    public:
        QPResult solve(const QPProblem& problem) const override
        {
            if (++calls_ == 3) {
                return {SolveStatus::IterationLimit, {}, 0.0, 0.0, "Test iteration limit."};
            }
            return solver_.solve(problem);
        }
    private:
        mutable unsigned calls_{};
        QpOasesSolver solver_;
    } solver;

    QPProblem hard(2);
    hard.Aineq = Eigen::RowVector2d(1.0, 0.0);
    hard.bineq = VectorX::Constant(1, 1.0);
    const std::array levels{
        TrackingTask{Eigen::RowVector2d(1.0, 0.0), VectorX::Constant(1, 2.0)},
        TrackingTask{MatrixX::Identity(2, 2), Eigen::Vector2d(-100.0, 4.0)}};
    const auto result = HierarchicalQPSolver(solver).solve(hard, levels, true);
    ASSERT_TRUE(result.solution);
    EXPECT_NEAR(result.solution.x(0), 1.0, 1e-7);
    EXPECT_LT(result.solution.inequality_violation, 1e-7);
    EXPECT_NEAR(result.level_residuals[0], 1.0, 1e-7);
    EXPECT_NEAR(result.level_residuals[1], std::hypot(101.0, 4.0), 1e-7);
    EXPECT_FALSE(result.solution.message.empty());
}

TEST(Optimization, HandlesRedundantAndInconsistentHardEqualities)
{
    const QpOasesSolver solver;
    const HierarchicalQPSolver cascade(solver);
    QPProblem hard(1);
    hard.Aeq = Eigen::Vector2d(1, 2);
    hard.beq = Eigen::Vector2d(1, 2);
    const auto result = cascade.solve(hard, {});
    ASSERT_TRUE(result.solution) << result.solution.message;
    EXPECT_NEAR(result.solution.x(0), 1, 1e-10);
    hard.beq(1) = 3;
    EXPECT_EQ(cascade.solve(hard, {}).solution.status, SolveStatus::Infeasible);
}

GeneralizedState standing()
{
    GeneralizedState state;
    state.p_WB.z() = 0.61;
    state.q_joint = VectorX::Zero(16);
    state.dq_joint = VectorX::Zero(16);
    for (int i = 0; i < 16; i += 4) {
        state.q_joint(i + 1) = 0.8;
        state.q_joint(i + 2) = -1.6;
    }
    return state;
}

const Plane kGround{Vector3::Zero(), Vector3::UnitZ(), true};

TEST(Wbc, StraightRollingContactHasUpwardsCentripetalAcceleration)
{
    auto state = standing();
    state.v_WB.x() = 0.33;
    state.dq_joint(3) = 3.0;
    const SyntheticRobotModel robot;
    const auto eval = robot.evaluate(state);
    ASSERT_TRUE(eval);
    const auto contact = buildWbcWheelGeometry(eval.data, kGround, LegId::RightFront, 0.11);
    ASSERT_TRUE(contact.frame) << contact.frame.status.message;
    EXPECT_NEAR(contact.rolling_acceleration_W.z(), 0.99, 1e-10);
    EXPECT_NEAR((contact.C.J_W * state.velocity()).norm(), 0.0, 1e-10);
    EXPECT_NEAR(contact.C0.J_W.col(9).norm(), 0, 1e-10);
    EXPECT_GT(contact.C.J_W.col(9).norm(), 0.1);
}

TEST(Wbc, TurningContactAccelerationMatchesDerivativeOfMovingContact)
{
    auto state = standing();
    state.q_WB = Quaternion(Eigen::AngleAxisd(0.23, Vector3::UnitX()));
    state.omega_B = Vector3(0.3, 0.4, 0.65);
    state.dq_joint(3) = 2.0;
    const SyntheticRobotModel robot;
    const auto eval = robot.evaluate(state);
    ASSERT_TRUE(eval);
    const auto& data = eval.data;
    const double radius = 0.11;
    const double offset = -0.043;
    const auto geometry = buildWbcWheelGeometry(data, kGround, LegId::RightFront, radius, offset);
    ASSERT_TRUE(geometry.frame);
    const Vector3 omega = data.wheel_fixed_frame[0].J_omega_W * state.velocity();
    const auto lever = [&](double dt) -> Vector3 {
        const Vector3 axis = Eigen::AngleAxisd(dt * omega.norm(), omega.normalized())
            * data.wheel_axis_y_W[0];
        const auto frame = makeContactFrame(kGround, offset * axis, axis);
        return offset * axis + radius * frame.radius_direction_W;
    };
    constexpr double dt = 1e-6;
    const Vector3 moving_v_dot = omega.cross((lever(dt) - lever(-dt)) / (2 * dt));
    const Vector3 expected = omega.cross(omega.cross(lever(0))) - moving_v_dot;
    EXPECT_LT((geometry.rolling_acceleration_W - expected).norm(), 1e-8);
}

TEST(Wbc, B2WTorqueReconstructsFullDynamicsAndContactSetChanges)
{
    WheelModelParameters model_params;
    model_params.geometry = {0.11973, 0.35, 0.35, 0, 0, 0.11};
    const PinocchioRobotModel robot(B2W_WBC_TEST_URDF, model_params);
    const auto eval = robot.evaluate(standing());
    ASSERT_TRUE(eval) << eval.status.message;
    const QpOasesSolver solver;
    WbcParameters params;
    params.torque_limits_nm = VectorX::Constant(16, 200.0);
    const auto& limits = robot.jointLimits();
    params.joint_limits.assign(limits.begin(), limits.end());
    ASSERT_TRUE(limits[0].position);
    EXPECT_DOUBLE_EQ(limits[0].position->upper_rad, 0.87);
    EXPECT_DOUBLE_EQ(limits[2].speed_rad_s, 14.0);
    EXPECT_FALSE(limits[3].position);
    EXPECT_DOUBLE_EQ(limits[3].torque_nm, 20.0);
    const WholeBodyController wbc(params, solver);
    WbcReference ref;
    ref.planned_support.fill(true);
    const auto stance = wbc.solve(eval.data, kGround, ref);
    ASSERT_TRUE(stance.status) << stance.status.message;
    EXPECT_EQ(stance.status.x.size(), 34);
    EXPECT_EQ(stance.udot.size(), 22);
    EXPECT_EQ(stance.torque.size(), 16);
    EXPECT_LT((stance.joint_udot - stance.udot.tail(16)).norm(), 1e-10);
    EXPECT_LT(stance.dynamics_residual, 1e-6);
    EXPECT_LT(stance.rolling_residual, 1e-6);
    EXPECT_LT(stance.status.inequality_violation, 1e-6);
    EXPECT_LT(stance.torque.cwiseAbs().maxCoeff(), 200.0);
    for (const auto& f : stance.force_W) {
        EXPECT_GE(f.z(), -1e-6);
        EXPECT_LE(f.head<2>().norm(), params.friction * f.z() + 1e-6);
    }

    ref.planned_support[0] = false;
    const auto swing = wbc.solve(eval.data, kGround, ref);
    ASSERT_TRUE(swing.status) << swing.status.message;
    EXPECT_EQ(swing.status.x.size(), 31);
    EXPECT_TRUE(swing.force_W[0].isZero(0));
    EXPECT_LT(swing.dynamics_residual, 1e-6);
    EXPECT_LT(swing.rolling_residual, 1e-6);

    ref.planned_support.fill(false);
    const auto flight = wbc.solve(eval.data, kGround, ref);
    ASSERT_TRUE(flight.status) << flight.status.message;
    EXPECT_EQ(flight.status.x.size(), 22);
    const Vector3 com_fall = eval.data.J_com_W * flight.udot + eval.data.Jdot_u_com_W;
    EXPECT_LT((com_fall + 9.81 * Vector3::UnitZ()).norm(), 1e-6);
    EXPECT_LT(flight.dynamics_residual, 1e-6);
    for (const auto& f : flight.force_W) {
        EXPECT_TRUE(f.isZero(0));
    }
}

}  // namespace
}  // namespace wql
