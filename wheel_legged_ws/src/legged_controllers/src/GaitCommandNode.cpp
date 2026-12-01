// Publishes keyboard-selected gait schedules and exits cleanly when ROS shuts down.

#include <exception>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ocs2_legged_robot_ros/ocs2_legged_robot_ros/gait/GaitKeyboardPublisher.h>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = rclcpp::Node::make_shared("legged_robot_mpc_mode_schedule");
    const auto robotType = node->declare_parameter<std::string>("robot_type", "a1");
    const auto controllerShare = ament_index_cpp::get_package_share_directory("legged_controllers");
    const auto gaitFile = node->declare_parameter<std::string>(
        "gait_file", controllerShare + "/config/" + robotType + "/gait.info");
    ocs2::legged_robot::GaitKeyboardPublisher publisher(node, gaitFile, "legged_robot", true);
    while (rclcpp::ok()) {
      publisher.getKeyboardCommand();
    }
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("legged_robot_mpc_mode_schedule"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
