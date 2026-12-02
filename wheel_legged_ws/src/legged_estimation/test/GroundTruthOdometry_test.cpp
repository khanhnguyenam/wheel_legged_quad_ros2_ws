#include "legged_estimation/GroundTruthOdometry.h"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

TEST(GroundTruthOdometry, DecodesBothSimulatorConventions) {
  nav_msgs::msg::Odometry odom;
  const Eigen::Quaterniond orientation(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()));
  odom.pose.pose.orientation.w = orientation.w(); odom.pose.pose.orientation.z = orientation.z();
  odom.pose.pose.position.x = 2.; odom.twist.twist.linear.x = 1.;
  odom.twist.twist.angular.x = .3; odom.twist.twist.angular.y = .2; odom.twist.twist.angular.z = .1;
  legged::GroundTruthBaseState state;
  ASSERT_TRUE(legged::decodeGroundTruthOdometry(odom, legged::GroundTruthTwistConvention::WorldVelocity, state));
  EXPECT_NEAR(state.linearVelocityWorld.x(), 1., 1e-12);
  EXPECT_NEAR(state.linearVelocityWorld.y(), 0., 1e-12);
  EXPECT_NEAR(state.angularVelocityWorld.x(), .3, 1e-12);
  ASSERT_TRUE(legged::decodeGroundTruthOdometry(odom, legged::GroundTruthTwistConvention::BodyVelocityEulerRates, state));
  EXPECT_NEAR(state.linearVelocityWorld.x(), 0., 1e-12);
  EXPECT_NEAR(state.linearVelocityWorld.y(), 1., 1e-12);
  EXPECT_NEAR(state.angularVelocityWorld.x(), -.2, 1e-12);
  EXPECT_NEAR(state.angularVelocityWorld.y(), .3, 1e-12);
  EXPECT_NEAR(state.angularVelocityWorld.z(), .1, 1e-12);
}

TEST(GroundTruthOdometry, RejectsInvalidStateWithoutReplacingOutput) {
  nav_msgs::msg::Odometry odom;
  legged::GroundTruthBaseState state;
  state.positionWorld.x() = 12.;
  odom.pose.pose.orientation.w = 0.;
  EXPECT_FALSE(legged::decodeGroundTruthOdometry(odom, legged::GroundTruthTwistConvention::WorldVelocity, state));
  EXPECT_DOUBLE_EQ(state.positionWorld.x(), 12.);
  odom.pose.pose.orientation.w = 1.;
  odom.twist.twist.linear.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(legged::decodeGroundTruthOdometry(odom, legged::GroundTruthTwistConvention::WorldVelocity, state));
}

TEST(GroundTruthOdometry, HandlesRotatedBodyAndEulerRates) {
  const double yaw = .7, pitch = .3, roll = -.2;
  const Eigen::Matrix3d rz = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d ry = Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Quaterniond q(rz * ry * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()).toRotationMatrix());
  nav_msgs::msg::Odometry odom;
  odom.pose.pose.orientation.w=q.w(); odom.pose.pose.orientation.x=q.x();
  odom.pose.pose.orientation.y=q.y(); odom.pose.pose.orientation.z=q.z();
  odom.twist.twist.linear.x=.8; odom.twist.twist.linear.y=-.2; odom.twist.twist.linear.z=.1;
  odom.twist.twist.angular.x=.4; odom.twist.twist.angular.y=-.5; odom.twist.twist.angular.z=.6;
  legged::GroundTruthBaseState state;
  ASSERT_TRUE(legged::decodeGroundTruthOdometry(odom, legged::GroundTruthTwistConvention::BodyVelocityEulerRates, state));
  const Eigen::Vector3d expectedAngular = .4 * rz * ry * Eigen::Vector3d::UnitX() - .5 * rz * Eigen::Vector3d::UnitY() + .6 * Eigen::Vector3d::UnitZ();
  EXPECT_NEAR((state.angularVelocityWorld-expectedAngular).norm(), 0., 1e-12);
  EXPECT_NEAR((state.linearVelocityWorld-q*Eigen::Vector3d(.8,-.2,.1)).norm(), 0., 1e-12);
}
