//
// Created by qiayuan on 2022/6/29.
//
#include <gtest/gtest.h>
#include <legged_common/ContactFriction.hpp>
#include <legged_common/LegOrder.hpp>
#include <legged_common/TorqueBounds.hpp>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>

#include <cmath>

#include <limits>
#include <stdexcept>

#include "legged_wbc/HoQp.h"

using namespace legged;

TEST(HoQP, twoTask) {
  srand(0);
  Task task0, task1;
  task0.a_ = matrix_t::Random(2, 4);
  task0.b_ = vector_t::Ones(2);
  task0.d_ = matrix_t::Random(2, 4);
  task0.f_ = vector_t::Ones(2);
  task1 = task0;
  task1.a_ = matrix_t::Ones(2, 4);
  std::shared_ptr<HoQp> hoQp0 = std::make_shared<HoQp>(task0);
  std::shared_ptr<HoQp> hoQp1 = std::make_shared<HoQp>(task1, hoQp0);

  vector_t x0 = hoQp0->getSolutions(), x_1 = hoQp1->getSolutions();
  vector_t slack0 = hoQp0->getStackedSlackSolutions(), slack_1 = hoQp1->getStackedSlackSolutions();

  scalar_t prec = 1e-6;

  if (slack0.isApprox(vector_t::Zero(slack0.size()))) EXPECT_TRUE((task0.a_ * x0).isApprox(task0.b_, prec));
  if (slack_1.isApprox(vector_t::Zero(slack_1.size()))) {
    EXPECT_TRUE((task1.a_ * x_1).isApprox(task1.b_, prec));
    EXPECT_TRUE((task0.a_ * x_1).isApprox(task0.b_, prec));
  }

  vector_t y = task0.d_ * x0;
  for (int i = 0; i < y.size(); ++i) EXPECT_TRUE(y[i] <= task0.f_[i] + slack0[i]);
  y = task1.d_ * x_1;
  for (int i = 0; i < y.size(); ++i) EXPECT_TRUE(y[i] <= task1.f_[i] + slack_1[i]);
}

TEST(HoQP, preservesHigherPriorityEqualityAndInequality) {
  matrix_t a0(1, 2);
  a0 << 1.0, 0.0;
  vector_t b0(1);
  b0 << 1.0;
  matrix_t d0(1, 2);
  d0 << 0.0, 1.0;
  vector_t f0(1);
  f0 << 0.5;

  matrix_t a1 = matrix_t::Identity(2, 2);
  vector_t b1(2);
  b1 << 4.0, 2.0;
  Task task0(a0, b0, d0, f0);
  Task task1(a1, b1, matrix_t::Zero(0, 2), vector_t::Zero(0));

  auto highPriority = std::make_shared<HoQp>(task0);
  HoQp lowPriority(task1, highPriority);
  const vector_t solution = lowPriority.getSolutions();

  ASSERT_TRUE(solution.allFinite());
  EXPECT_NEAR(solution(0), 1.0, 1e-6);
  EXPECT_LE(solution(1), 0.5 + 1e-6);
  EXPECT_NEAR(solution(1), 0.5, 1e-5);
}

TEST(HoQP, rejectsNonFiniteProblemData) {
  matrix_t a(1, 1);
  a(0, 0) = std::numeric_limits<scalar_t>::quiet_NaN();
  vector_t b = vector_t::Zero(1);
  Task task(a, b, matrix_t::Zero(0, 1), vector_t::Zero(0));

  EXPECT_THROW(HoQp problem(task), std::runtime_error);
}

TEST(ContactFriction, PreservesEachExistingPyramidAndRowOrder) {
  const auto leg = legged::frictionPyramid(.6, legged::FrictionRowOrder::NormalFirst);
  Eigen::Matrix<double,5,3> expected;
  expected << 0,0,-1, 1,0,-.6, -1,0,-.6, 0,1,-.6, 0,-1,-.6;
  EXPECT_TRUE(leg.isApprox(expected, 0.));
  const auto wheel = legged::frictionPyramid(.6/std::sqrt(2.), legged::FrictionRowOrder::NormalLast);
  EXPECT_TRUE(wheel.row(4).isApprox(expected.row(0), 0.));
  EXPECT_NEAR(wheel(0,2), -.6/std::sqrt(2.), 1e-15);
}

TEST(LegOrder, MatchesAllOcs2ContactModes) {
  for (std::size_t mode = 0; mode < 16; ++mode) {
    const auto ocs2 = ocs2::legged_robot::modeNumber2StanceLeg(mode);
    const auto canonical = wql::contactsFromOcs2(ocs2);
    EXPECT_EQ(ocs2::legged_robot::stanceLeg2ModeNumber(wql::contactsToOcs2(canonical)), mode);
    EXPECT_EQ(canonical[0], ocs2[1]);
    EXPECT_EQ(canonical[1], ocs2[0]);
    EXPECT_EQ(canonical[2], ocs2[3]);
    EXPECT_EQ(canonical[3], ocs2[2]);
  }
}

TEST(TorqueBounds, HandlesMappedEffortAndNonzeroBias) {
  Eigen::MatrixXd map(2, 2); map << 1., 2., -.5, 1.;
  Eigen::VectorXd bias(2); bias << .3, -.4;
  Eigen::VectorXd limit(2); limit << 3., 2.;
  Eigen::MatrixXd rows(4, 2); Eigen::VectorXd upper(4);
  legged::writeTorqueBounds(map, bias, limit, rows, upper);
  EXPECT_TRUE(rows.topRows(2).isApprox(map));
  EXPECT_TRUE(rows.bottomRows(2).isApprox(-map));
  Eigen::VectorXd expected(4); expected << 2.7, 2.4, 3.3, 1.6;
  EXPECT_TRUE(upper.isApprox(expected));
}
