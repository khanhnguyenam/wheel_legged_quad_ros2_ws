// Preserves the ROS 1 command-to-target mathematics while using ROS 2 topics and TF.

#include "legged_controllers/TargetTrajectoriesPublisher.h"
#include <legged_common/PlanarCommand.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_ros2_interfaces/common/RosMsgConversions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace {

ocs2::scalar_t targetDisplacementVelocity;
ocs2::scalar_t targetRotationVelocity;
ocs2::scalar_t comHeight;
ocs2::vector_t defaultJointState(12);
ocs2::scalar_t timeToTarget;

ocs2::scalar_t estimateTimeToTarget(const ocs2::vector_t& desiredBaseDisplacement) {
  const auto dx = desiredBaseDisplacement(0);
  const auto dy = desiredBaseDisplacement(1);
  const auto dyaw = desiredBaseDisplacement(3);
  const auto rotationTime = std::abs(dyaw) / targetRotationVelocity;
  const auto displacementTime = std::sqrt(dx * dx + dy * dy) / targetDisplacementVelocity;
  return std::max(rotationTime, displacementTime);
}

ocs2::TargetTrajectories targetPoseToTargetTrajectories(const ocs2::vector_t& targetPose,
                                                        const ocs2::SystemObservation& observation,
                                                        ocs2::scalar_t targetReachingTime) {
  const ocs2::scalar_array_t timeTrajectory{observation.time, targetReachingTime};

  ocs2::vector_t currentPose = observation.state.segment<6>(6);
  currentPose(2) = comHeight;
  currentPose(4) = 0.0;
  currentPose(5) = 0.0;
  ocs2::vector_array_t stateTrajectory(2, ocs2::vector_t::Zero(observation.state.size()));
  stateTrajectory[0] << ocs2::vector_t::Zero(6), currentPose, defaultJointState;
  stateTrajectory[1] << ocs2::vector_t::Zero(6), targetPose, defaultJointState;

  const ocs2::vector_array_t inputTrajectory(2, ocs2::vector_t::Zero(observation.input.size()));
  return {timeTrajectory, stateTrajectory, inputTrajectory};
}

ocs2::TargetTrajectories goalToTargetTrajectories(const ocs2::vector_t& goal,
                                                  const ocs2::SystemObservation& observation) {
  const ocs2::vector_t currentPose = observation.state.segment<6>(6);
  ocs2::vector_t targetPose(6);
  targetPose << goal(0), goal(1), comHeight, goal(3), 0.0, 0.0;
  const auto targetReachingTime = observation.time + estimateTimeToTarget(targetPose - currentPose);
  return targetPoseToTargetTrajectories(targetPose, observation, targetReachingTime);
}

ocs2::TargetTrajectories cmdVelToTargetTrajectories(const ocs2::vector_t& cmdVel,
                                                    const ocs2::SystemObservation& observation) {
  const ocs2::vector_t currentPose = observation.state.segment<6>(6);
  const Eigen::Matrix<ocs2::scalar_t, 3, 1> zyx = currentPose.tail(3);
  const ocs2::vector_t cmdVelRot = ocs2::getRotationMatrixFromZyxEulerAngles(zyx) * cmdVel.head(3);

  ocs2::vector_t targetPose(6);
  targetPose << currentPose(0) + cmdVelRot(0) * timeToTarget,
      currentPose(1) + cmdVelRot(1) * timeToTarget, comHeight,
      currentPose(3) + cmdVel(3) * timeToTarget, 0.0, 0.0;

  auto trajectories = targetPoseToTargetTrajectories(targetPose, observation, observation.time + timeToTarget);
  trajectories.stateTrajectory[0].head(3) = cmdVelRot;
  trajectories.stateTrajectory[1].head(3) = cmdVelRot;
  return trajectories;
}

}  // namespace

namespace legged {

TargetTrajectoriesPublisher::TargetTrajectoriesPublisher(
    rclcpp::Node::SharedPtr node, const std::string& topicPrefix,
    CmdToTargetTrajectories goalToTargetTrajectories,
    CmdToTargetTrajectories cmdVelToTargetTrajectories)
    : goalToTargetTrajectories_(std::move(goalToTargetTrajectories)),
      cmdVelToTargetTrajectories_(std::move(cmdVelToTargetTrajectories)),
      buffer_(node->get_clock()),
      tfListener_(buffer_, node, false) {
  maxLinearX_ = node->declare_parameter<double>("max_linear_x", 1.0);
  maxLinearY_ = node->declare_parameter<double>("max_linear_y", 0.8);
  maxAngularZ_ = node->declare_parameter<double>("max_angular_z", 1.57);
  maxLinearAcceleration_ = node->declare_parameter<double>("max_linear_acceleration", 0.5);
  maxAngularAcceleration_ = node->declare_parameter<double>("max_angular_acceleration", 1.0);
  if (maxLinearX_ <= 0.0 || maxLinearY_ <= 0.0 || maxAngularZ_ <= 0.0 ||
      maxLinearAcceleration_ <= 0.0 || maxAngularAcceleration_ <= 0.0) {
    throw std::invalid_argument("cmd_vel limits and acceleration limits must be positive");
  }

  targetTrajectoriesPublisher_ =
      std::make_unique<TargetTrajectoriesRosPublisher>(node, rclcpp::QoS(1), topicPrefix);

  observationSub_ = node->create_subscription<ocs2_ros2_msgs::msg::MpcObservation>(
      topicPrefix + "/mpc_observation", rclcpp::QoS(1),
      [this](const ocs2_ros2_msgs::msg::MpcObservation::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(latestObservationMutex_);
        latestObservation_ = ros_msg_conversions::readObservationMsg(*msg);
      });

  goalSub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal", rclcpp::QoS(1),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        SystemObservation observation;
        {
          std::lock_guard<std::mutex> lock(latestObservationMutex_);
          observation = latestObservation_;
        }
        if (observation.time == 0.0) {
          return;
        }

        geometry_msgs::msg::PoseStamped pose;
        try {
          buffer_.transform(*msg, pose, "odom", tf2::durationFromSec(0.2));
        } catch (const tf2::TransformException& error) {
          RCLCPP_WARN(rclcpp::get_logger("legged_robot_target"), "%s", error.what());
          return;
        }

        vector_t command = vector_t::Zero(6);
        command.head<3>() << pose.pose.position.x, pose.pose.position.y, pose.pose.position.z;
        const Eigen::Quaternion<scalar_t> orientation(pose.pose.orientation.w, pose.pose.orientation.x,
                                                      pose.pose.orientation.y, pose.pose.orientation.z);
        const auto xyz = orientation.toRotationMatrix().eulerAngles(0, 1, 2);
        command.tail<3>() << xyz.z(), xyz.y(), xyz.x();
        targetTrajectoriesPublisher_->publishTargetTrajectories(
            goalToTargetTrajectories_(command, observation));
      });

  cmdVelSub_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(1), [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        SystemObservation observation;
        {
          std::lock_guard<std::mutex> lock(latestObservationMutex_);
          observation = latestObservation_;
        }
        if (observation.time == 0.0) {
          return;
        }

        const wql::PlanarCommand reference{msg->linear.x, msg->angular.z, msg->linear.y};
        if (!reference.isFinite()) return;
        vector_t requestedCommand = vector_t::Zero(4);
        requestedCommand << std::clamp(reference.forward_mps, -maxLinearX_, maxLinearX_),
            std::clamp(reference.lateral_mps, -maxLinearY_, maxLinearY_), 0.0,
            std::clamp(reference.yaw_rad_s, -maxAngularZ_, maxAngularZ_);

        vector_t command;
        {
          std::lock_guard<std::mutex> lock(commandMutex_);
          const bool stopRequested = requestedCommand.head<2>().squaredNorm() < 1e-12 &&
                                     std::abs(requestedCommand(3)) < 1e-12;
          if (stopRequested) {
            filteredVelocityCommand_.setZero();
          } else {
            const scalar_t rawDt = lastVelocityCommandTime_ >= 0.0
                                       ? observation.time - lastVelocityCommandTime_
                                       : 0.05;
            const scalar_t dt = std::clamp(rawDt, 0.0, 0.1);

            vector_t linearDelta = requestedCommand.head<2>() - filteredVelocityCommand_.head<2>();
            const scalar_t maxLinearStep = maxLinearAcceleration_ * dt;
            if (linearDelta.norm() > maxLinearStep && linearDelta.norm() > 0.0) {
              linearDelta *= maxLinearStep / linearDelta.norm();
            }
            filteredVelocityCommand_.head<2>() += linearDelta;
            filteredVelocityCommand_(2) = 0.0;

            const scalar_t angularDelta = std::clamp(
                requestedCommand(3) - filteredVelocityCommand_(3),
                -maxAngularAcceleration_ * dt, maxAngularAcceleration_ * dt);
            filteredVelocityCommand_(3) += angularDelta;
          }
          lastVelocityCommandTime_ = observation.time;
          command = filteredVelocityCommand_;
        }
        targetTrajectoriesPublisher_->publishTargetTrajectories(
            cmdVelToTargetTrajectories_(command, observation));
      });
}

}  // namespace legged

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = rclcpp::Node::make_shared("legged_robot_target");
    const auto robotType = node->declare_parameter<std::string>("robot_type", "a1");
    const auto share = ament_index_cpp::get_package_share_directory("legged_controllers");
    const auto referenceFile = node->declare_parameter<std::string>(
        "reference_file", share + "/config/" + robotType + "/reference.info");
    const auto taskFile = node->declare_parameter<std::string>(
        "task_file", share + "/config/" + robotType + "/task.info");

    ocs2::loadData::loadCppDataType(referenceFile, "comHeight", comHeight);
    ocs2::loadData::loadEigenMatrix(referenceFile, "defaultJointState", defaultJointState);
    ocs2::loadData::loadCppDataType(referenceFile, "targetRotationVelocity", targetRotationVelocity);
    ocs2::loadData::loadCppDataType(referenceFile, "targetDisplacementVelocity", targetDisplacementVelocity);
    ocs2::loadData::loadCppDataType(taskFile, "mpc.timeHorizon", timeToTarget);

    legged::TargetTrajectoriesPublisher publisher(node, "legged_robot", &goalToTargetTrajectories,
                                                  &cmdVelToTargetTrajectories);
    rclcpp::spin(node);
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("legged_robot_target"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
