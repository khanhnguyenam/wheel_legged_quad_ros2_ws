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

TEST(GroundTruthOdometry, BothSourcesProduceTheSameWorldState) {
  const Eigen::Quaterniond q = Eigen::AngleAxisd(.73, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(-.28, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(.19, Eigen::Vector3d::UnitX());
  nav_msgs::msg::Odometry legged;
  legged.pose.pose.orientation.w = q.w(); legged.pose.pose.orientation.x = q.x();
  legged.pose.pose.orientation.y = q.y(); legged.pose.pose.orientation.z = q.z();
  legged.pose.pose.position.x = 1.2; legged.pose.pose.position.y = -.4; legged.pose.pose.position.z = .6;
  legged.twist.twist.linear.x = .8; legged.twist.twist.linear.y = -.3; legged.twist.twist.linear.z = .2;
  legged.twist.twist.angular.x = .4; legged.twist.twist.angular.y = -.2; legged.twist.twist.angular.z = .3;
  legged::GroundTruthBaseState expected;
  ASSERT_TRUE(legged::decodeGroundTruthOdometry(legged, legged::GroundTruthTwistConvention::BodyVelocityEulerRates, expected));
  auto wheel = legged;
  wheel.twist.twist.linear.x = expected.linearVelocityWorld.x();
  wheel.twist.twist.linear.y = expected.linearVelocityWorld.y();
  wheel.twist.twist.linear.z = expected.linearVelocityWorld.z();
  wheel.twist.twist.angular.x = expected.angularVelocityWorld.x();
  wheel.twist.twist.angular.y = expected.angularVelocityWorld.y();
  wheel.twist.twist.angular.z = expected.angularVelocityWorld.z();
  legged::GroundTruthBaseState actual;
  ASSERT_TRUE(legged::decodeGroundTruthOdometry(wheel, legged::GroundTruthTwistConvention::WorldVelocity, actual));
  EXPECT_NEAR((expected.positionWorld - actual.positionWorld).norm(), 0., 1e-12);
  EXPECT_NEAR((expected.linearVelocityWorld - actual.linearVelocityWorld).norm(), 0., 1e-12);
  EXPECT_NEAR((expected.angularVelocityWorld - actual.angularVelocityWorld).norm(), 0., 1e-12);
  EXPECT_NEAR(expected.orientationWorldFromBody.angularDistance(actual.orientationWorldFromBody), 0., 1e-12);
}

TEST(GroundTruthOdometry, StandardBodyTwistMatchesWorldAtRotatedPose) {
  nav_msgs::msg::Odometry body;
  const Eigen::Quaterniond q = Eigen::AngleAxisd(.73, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(-.28, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(.19, Eigen::Vector3d::UnitX());
  body.pose.pose.orientation.w=q.w(); body.pose.pose.orientation.x=q.x();
  body.pose.pose.orientation.y=q.y(); body.pose.pose.orientation.z=q.z();
  const Eigen::Vector3d linear(.8, -.3, .2), angular(.4, -.2, .3);
  body.twist.twist.linear.x=linear.x(); body.twist.twist.linear.y=linear.y(); body.twist.twist.linear.z=linear.z();
  body.twist.twist.angular.x=angular.x(); body.twist.twist.angular.y=angular.y(); body.twist.twist.angular.z=angular.z();
  legged::GroundTruthBaseState actual;
  ASSERT_TRUE(legged::decodeGroundTruthOdometry(body, legged::GroundTruthTwistConvention::BodyVelocity, actual));
  EXPECT_NEAR((actual.linearVelocityWorld-q*linear).norm(), 0., 1e-12);
  EXPECT_NEAR((actual.angularVelocityWorld-q*angular).norm(), 0., 1e-12);
}

TEST(GroundTruthOdometry, ConvertsEulerRateCovarianceIntoBodyTwist) {
  nav_msgs::msg::Odometry raw;
  const double yaw=.4, pitch=.3, roll=-.2;
  const Eigen::Matrix3d rz=Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d ry=Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Quaterniond q(rz*ry*Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX()).toRotationMatrix());
  raw.pose.pose.orientation.w=q.w(); raw.pose.pose.orientation.x=q.x();
  raw.pose.pose.orientation.y=q.y(); raw.pose.pose.orientation.z=q.z();
  raw.twist.twist.angular.x=.4; raw.twist.twist.angular.y=-.2; raw.twist.twist.angular.z=.3;
  using Cov=Eigen::Matrix<double,6,6,Eigen::RowMajor>;
  Eigen::Matrix<double,6,6> factor=Eigen::Matrix<double,6,6>::Identity();
  factor(0,3)=.2; factor(1,4)=-.3; factor(2,5)=.1;
  const Eigen::Matrix<double,6,6> input=factor*factor.transpose();
  Eigen::Map<Cov>(raw.twist.covariance.data())=input;
  legged::GroundTruthBaseState world;
  ASSERT_TRUE(legged::decodeGroundTruthOdometry(raw, legged::GroundTruthTwistConvention::BodyVelocityEulerRates, world));
  const auto result=legged::bodyOdometryFromEulerRates(raw, world);
  Eigen::Matrix<double,6,6> J=Eigen::Matrix<double,6,6>::Identity();
  J.block<3,1>(3,3)=q.conjugate()*(rz*ry*Eigen::Vector3d::UnitX());
  J.block<3,1>(3,4)=q.conjugate()*(rz*Eigen::Vector3d::UnitY());
  J.block<3,1>(3,5)=q.conjugate()*Eigen::Vector3d::UnitZ();
  const Eigen::Map<const Cov> actual(result.twist.covariance.data());
  EXPECT_NEAR((actual-J*input*J.transpose()).norm(), 0., 1e-12);
  const Eigen::Vector3d got(result.twist.twist.angular.x,result.twist.twist.angular.y,result.twist.twist.angular.z);
  EXPECT_NEAR((got-q.conjugate()*world.angularVelocityWorld).norm(), 0., 1e-12);
}
