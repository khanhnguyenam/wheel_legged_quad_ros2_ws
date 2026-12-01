// Runs the robot-specific OCS2 SQP-MPC solver as an independent ROS 2 node.

#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <ocs2_legged_robot_ros/ocs2_legged_robot_ros/gait/GaitReceiver.h>
#include <ocs2_ros2_interfaces/mpc/MPC_ROS_Interface.h>
#include <ocs2_ros2_interfaces/synchronized_module/RosReferenceManager.h>
#include <ocs2_sqp/SqpMpc.h>

#include "legged_interface/LeggedInterface.h"
#include "legged_controllers/RobotResourceResolver.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    constexpr char robotName[] = "legged_robot";
    auto node = rclcpp::Node::make_shared("legged_mpc");
    
    const auto robotType              = node->declare_parameter<std::string>("robot_type", "a1");
    const auto descriptionPackage     = node->declare_parameter<std::string>("description_package", "legged_unitree_description");
    const auto urdfRelativePath       = node->declare_parameter<std::string>("urdf_relative_path", "");
    const auto taskFileOverride       = node->declare_parameter<std::string>("task_file", "");
    const auto referenceFileOverride  = node->declare_parameter<std::string>("reference_file", "");
    const auto urdfFileOverride       = node->declare_parameter<std::string>("urdf_file", "");

    const auto files = legged::resolveRobotResourceFiles(robotType, descriptionPackage, urdfRelativePath,
                                                         taskFileOverride, referenceFileOverride, urdfFileOverride);                                                               

    legged::LeggedInterface interface(files.task, files.urdf, files.reference);
    interface.setupOptimalControlProblem(files.task, files.urdf, files.reference, false);

    auto rosReferenceManager =
        std::make_shared<ocs2::RosReferenceManager>(robotName, interface.getReferenceManagerPtr());
    rosReferenceManager->subscribe(node, rclcpp::QoS(1));

    auto gaitReceiver = std::make_shared<ocs2::legged_robot::GaitReceiver>(
        node, interface.getSwitchedModelReferenceManagerPtr()->getGaitSchedule(), robotName);

    ocs2::SqpMpc mpc(interface.mpcSettings(), interface.sqpSettings(), interface.getOptimalControlProblem(),
                     interface.getInitializer());
    mpc.getSolverPtr()->setReferenceManager(rosReferenceManager);
    mpc.getSolverPtr()->addSynchronizedModule(gaitReceiver);

    RCLCPP_INFO(node->get_logger(), "Starting standalone MPC for robot_type=%s", robotType.c_str());
    ocs2::MPC_ROS_Interface mpcRosInterface(mpc, robotName);
    mpcRosInterface.launchNodes(node, rclcpp::QoS(1));
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("legged_mpc"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
