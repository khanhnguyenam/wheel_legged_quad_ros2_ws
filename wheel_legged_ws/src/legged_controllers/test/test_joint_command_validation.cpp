#include "legged_controllers/EffortCommandValidation.h"
#include <gtest/gtest.h>
#include <limits>

TEST(EffortCommandValidation, MapsNamesAndRejectsMalformedInputs) {
  const std::vector<std::string> names{"leg", "wheel"};
  const std::vector<double> limits{100.0, 5.0};
  std::vector<double> result;
  sensor_msgs::msg::JointState message;
  message.name = {"wheel", "leg"};
  message.effort = {2.0, -10.0};
  ASSERT_TRUE(legged::mapEffortCommand(message, names, limits, result));
  EXPECT_EQ(result, (std::vector<double>{-10.0, 2.0}));
  message.effort[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(legged::mapEffortCommand(message, names, limits, result));
  message.effort[0] = 5.1;
  EXPECT_FALSE(legged::mapEffortCommand(message, names, limits, result));
  message.effort[0] = 1.0;
  message.name[1] = "wheel";
  EXPECT_FALSE(legged::mapEffortCommand(message, names, limits, result));
  message.name[1] = "leg";
  message.header.stamp.nanosec = 1000000000;
  EXPECT_FALSE(legged::mapEffortCommand(message, names, limits, result));
  message.header.stamp.nanosec = 0;
  message.effort.pop_back();
  EXPECT_FALSE(legged::mapEffortCommand(message, names, limits, result));
  EXPECT_EQ(result, (std::vector<double>{-10.0, 2.0}));
}
