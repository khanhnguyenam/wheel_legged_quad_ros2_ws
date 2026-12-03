// Verifies ros2_control interface creation and safe-command initialization in the shared legged hardware base.

#include <gtest/gtest.h>

#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include "legged_hw/LeggedHW.h"
#include <legged_common/hardware_interface/JointCommand.h>
#include <legged_common/LegOrder.hpp>
#include <legged_common/PlanarCommand.hpp>

namespace {

class TestLeggedHW final : public legged::LeggedHW {
 public:
  hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration&) override {
    return hardware_interface::return_type::OK;
  }
  hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override {
    return hardware_interface::return_type::OK;
  }
  void safe() { setSafeCommands(); }
};

hardware_interface::InterfaceInfo interface(const std::string& name) {
  hardware_interface::InterfaceInfo result;
  result.name = name;
  return result;
}

TEST(LeggedHW, exportsHybridJointAndSensorInterfaces) {
  hardware_interface::HardwareInfo info;
  info.name = "test_legged_system";
  info.type = "system";

  hardware_interface::ComponentInfo joint;
  joint.name = "LF_HAA";
  joint.state_interfaces = {interface("position"), interface("velocity"), interface("effort")};
  joint.command_interfaces = {interface("position"), interface("velocity"), interface("kp"), interface("kd"), interface("effort")};
  info.joints.push_back(joint);

  hardware_interface::ComponentInfo imu;
  imu.name = "base_imu";
  imu.state_interfaces = {interface("orientation.x"), interface("orientation.y"), interface("orientation.z"),
                          interface("orientation.w"), interface("angular_velocity.x"), interface("angular_velocity.y"),
                          interface("angular_velocity.z"), interface("linear_acceleration.x"),
                          interface("linear_acceleration.y"), interface("linear_acceleration.z")};
  info.sensors.push_back(imu);

  hardware_interface::ComponentInfo contact;
  contact.name = "LF_FOOT";
  contact.state_interfaces = {interface("contact")};
  info.sensors.push_back(contact);

  TestLeggedHW hardware;
  ASSERT_EQ(hardware.on_init(info), TestLeggedHW::CallbackReturn::SUCCESS);
  auto states = hardware.export_state_interfaces();
  auto commands = hardware.export_command_interfaces();
  EXPECT_EQ(states.size(), 14U);
  EXPECT_EQ(commands.size(), 5U);
  EXPECT_EQ(states[6].get_name(), "base_imu/orientation.w");
  EXPECT_DOUBLE_EQ(states[6].get_value(), 1.0);

  hardware.safe();
  EXPECT_EQ(commands[2].get_name(), "LF_HAA/kp");
  EXPECT_DOUBLE_EQ(commands[2].get_value(), 0.0);
  EXPECT_EQ(commands[3].get_name(), "LF_HAA/kd");
  EXPECT_DOUBLE_EQ(commands[3].get_value(), 3.0);
}

}  // namespace

TEST(JointCommand, ComputesHybridAndTorqueOnlyEffort) {
  const legged::JointCommand hybrid{1.0, 0.5, 20.0, 3.0, 2.0};
  EXPECT_DOUBLE_EQ(legged::jointEffort(hybrid, 0.8, 0.1), 20.0 * (1.0 - 0.8) + 3.0 * (0.5 - 0.1) + 2.0);
  const legged::JointCommand torqueOnly{0.0, 0.0, 0.0, 0.0, -7.0};
  EXPECT_DOUBLE_EQ(legged::jointEffort(torqueOnly, 1.2, -3.0), -7.0);
}

TEST(LegOrder, ContactModesRoundTripAcrossAllSupportCombinations) {
  for (unsigned mode = 0; mode < 16; ++mode) {
    const std::array<bool, 4> ocs2{bool(mode & 8), bool(mode & 4), bool(mode & 2), bool(mode & 1)};
    const auto canonical = wql::contactsFromOcs2(ocs2);
    EXPECT_EQ(wql::contactsToOcs2(canonical), ocs2);
    EXPECT_EQ(canonical[0], ocs2[1]);
    EXPECT_EQ(canonical[1], ocs2[0]);
    EXPECT_EQ(canonical[2], ocs2[3]);
    EXPECT_EQ(canonical[3], ocs2[2]);
  }
}

TEST(PlanarCommand, PreservesBodyAxesAndRejectsNonfiniteValues) {
  const wql::PlanarCommand command{.5, .2, -.1};
  EXPECT_TRUE(command.isFinite());
  EXPECT_DOUBLE_EQ(command.forward_mps, .5);
  EXPECT_DOUBLE_EQ(command.lateral_mps, -.1);
  EXPECT_DOUBLE_EQ(command.yaw_rad_s, .2);
  EXPECT_FALSE((wql::PlanarCommand{0., 0., std::numeric_limits<double>::quiet_NaN()}).isFinite());
}
