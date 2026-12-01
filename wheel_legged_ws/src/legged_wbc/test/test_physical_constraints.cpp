#include "legged_interface/constraint/FrictionCone.hpp"
#include "legged_interface/cost/TrajectoryCost.hpp"
#include "legged_wbc/constraint/JointMotionConstraint.hpp"

#include <gtest/gtest.h>

namespace wql {
namespace {

TEST(PhysicalConstraint, RotatedTireConeMatchesCoulombAndItsJacobian)
{
    const Matrix3 basis = Eigen::AngleAxisd(.37, Vector3::UnitY()).toRotationMatrix();
    const auto cone = buildFrictionCone(basis, .6, 12.0);
    const double tangential = .6 * 30. / std::sqrt(2.0);
    const Vector3 on_boundary = basis * Vector3(tangential, -tangential, 30.);
    EXPECT_NEAR(cone.circularMargin(on_boundary), 0., 1e-12);
    EXPECT_LE(cone.residual(on_boundary).maxCoeff(), 1e-12);
    EXPECT_GT(cone.residual(basis * Vector3(0., 0., 8.0)).maxCoeff(), 0.);
    EXPECT_GT(cone.residual(-basis.col(2)).maxCoeff(), 0.);
    EXPECT_LT(cone.circularMargin(basis * Vector3(30., 0., 30.)), 0.);
    constexpr double step = 1e-6;
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
        const Vector3 e = step * Vector3::Unit(axis);
        const FrictionBounds derivative = (cone.residual(on_boundary + e) - cone.residual(on_boundary - e)) / (2. * step);
        EXPECT_LT((derivative - cone.jacobian_W.col(axis)).norm(), 1e-8);
    }
    EXPECT_THROW(buildFrictionCone(2.0 * basis, .6), std::invalid_argument);
}

TEST(PhysicalConstraint, RevoluteJointPreviewEnforcesPositionAndContinuousWheelEnforcesSpeed)
{
    const std::array limits{JointLimits{4., 20., JointPositionLimits{-1., 1.}},
                            JointLimits{8., 20., std::nullopt}};
    QPProblem problem(2);
    constrainJointMotion(problem, Eigen::Matrix2d::Identity(), Eigen::Vector2d(.99, 150.),
                         Eigen::Vector2d(.25, 4.), limits, .08);
    const auto max_violation = [&](const Eigen::Vector2d& acceleration) {
        return (problem.Aineq * acceleration - problem.bineq).maxCoeff();
    };
    EXPECT_GT(max_violation(Eigen::Vector2d::Zero()), 0.);
    EXPECT_LE(max_violation(Eigen::Vector2d(-10., 0.)), 0.);
    EXPECT_GT(max_violation(Eigen::Vector2d(-10., 60.)), 0.);
}

TEST(TrackingCost, ExactGradientAndHessianMatchFiniteDifferencesAndAssembledQp)
{
    Eigen::Matrix<double, 3, 2> map;
    map << 1., .3, -.8, 2., .4, .2;
    const Vector3 nominal(1., .3, -.2);
    const Vector3 target(.2, -.4, .5);
    const Vector3 weights(4., .2, 0.);
    const Eigen::Vector2d x(.12, -.28);
    const auto evaluation = evaluateTrackingCost(map, nominal, target, weights, x);
    const auto origin = evaluateTrackingCost(map, nominal, target, weights, Eigen::Vector2d::Zero());
    QPProblem problem(2);
    addDiagonalTrackingCost(problem, map, nominal, target, weights);
    EXPECT_LT((evaluation.hessian - problem.Q).norm(), 1e-12);
    EXPECT_LT((evaluation.gradient - problem.Q * x - problem.c).norm(), 1e-12);
    EXPECT_NEAR(evaluation.value - origin.value, .5 * x.dot(problem.Q * x) + problem.c.dot(x), 1e-12);
    constexpr double step = 1e-6;
    for (Eigen::Index axis = 0; axis < 2; ++axis) {
        const Eigen::Vector2d dx = step * Eigen::Vector2d::Unit(axis);
        const auto left = evaluateTrackingCost(map, nominal, target, weights, x - dx);
        const auto right = evaluateTrackingCost(map, nominal, target, weights, x + dx);
        EXPECT_NEAR((right.value - left.value) / (2. * step), evaluation.gradient(axis), 1e-8);
        EXPECT_LT(((right.gradient - left.gradient) / (2. * step) - evaluation.hessian.col(axis)).norm(), 1e-8);
    }
    EXPECT_THROW(addDiagonalTrackingCost(problem, map, nominal, target, -weights), std::invalid_argument);
}

}  // namespace
}  // namespace wql
