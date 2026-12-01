// Simulates the OCS2 model through MRT to validate the standalone MPC without robot hardware.

#include <chrono>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <ocs2_legged_robot/gait/LegLogic.h>
#include <ocs2_ros2_msgs/srv/reset.hpp>
#include <ocs2_ros2_interfaces/mrt/MRT_ROS_Dummy_Loop.h>
#include <ocs2_ros2_interfaces/mrt/MRT_ROS_Interface.h>

#include "legged_interface/LeggedInterface.h"
#include "legged_controllers/RobotResourceResolver.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    constexpr char robotName[] = "legged_robot";
    auto node = rclcpp::Node::make_shared("legged_dummy");

    const auto robotType = node->declare_parameter<std::string>("robot_type", "a1");
    const auto descriptionPackage = node->declare_parameter<std::string>("description_package", "legged_unitree_description");
    const auto urdfRelativePath = node->declare_parameter<std::string>("urdf_relative_path", "");
    const auto taskFileOverride = node->declare_parameter<std::string>("task_file", "");
    const auto referenceFileOverride = node->declare_parameter<std::string>("reference_file", "");
    const auto urdfFileOverride = node->declare_parameter<std::string>("urdf_file", "");
    const auto files = legged::resolveRobotResourceFiles(robotType, descriptionPackage, urdfRelativePath,
                                                          taskFileOverride, referenceFileOverride, urdfFileOverride);

    // The MPC process owns CppAD compilation. Wait until its reset service proves that all generated libraries are ready.
    auto mpcResetClient = node->create_client<ocs2_ros2_msgs::srv::Reset>(std::string(robotName) + "/mpc_reset");
    while (rclcpp::ok() && !mpcResetClient->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_INFO(node->get_logger(), "Waiting for the standalone MPC to finish initialization...");
    }
    if (!rclcpp::ok()) {
      return 0;
    }

    legged::LeggedInterface interface(files.task, files.urdf, files.reference, false, false);
    interface.setupOptimalControlProblem(files.task, files.urdf, files.reference, false);

    ocs2::MRT_ROS_Interface mrt(robotName);
    mrt.initRollout(&interface.getRollout());
    mrt.launchNodes(node, rclcpp::QoS(1));

    ocs2::SystemObservation initialObservation;
    initialObservation.time = 0.0;
    initialObservation.state = interface.getInitialState();
    initialObservation.input = ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim);
    initialObservation.mode = ocs2::legged_robot::ModeNumber::STANCE;

    const ocs2::TargetTrajectories initialTarget({initialObservation.time}, {initialObservation.state},
                                                  {initialObservation.input});
    ocs2::MRT_ROS_Dummy_Loop loop(mrt, interface.mpcSettings().mrtDesiredFrequency_,
                                  interface.mpcSettings().mpcDesiredFrequency_);
    loop.run(initialObservation, initialTarget);
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("legged_dummy"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
