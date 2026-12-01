//
// Created by khanhNguyen on 2026/9/15.
//
// Bridges GUI gait and velocity requests to the existing legged-control topics
// and stops the robot when commands become stale.

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_legged_robot/gait/ModeSequenceTemplate.h>
#include <ocs2_legged_robot_ros/ocs2_legged_robot_ros/gait/ModeSequenceTemplateRos.h>
#include <ocs2_ros2_msgs/msg/mode_schedule.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace legged_control_gui
{

class CommandBridge final : public rclcpp::Node
{
public:
  CommandBridge()
  : Node("legged_control_gui_bridge")
  {
    loadParameters();
    validateParameters();
    loadGaits();
    createPublishers();
    createSubscriptions();
    createWatchdogTimer();

    publishAvailableGaits();
    publishZeroVelocity();
    publishStatus("STOPPED: bridge ready for robot_type=" + robotType_);

  }

private:
  using SteadyClock = std::chrono::steady_clock;

  void loadParameters()
  {
    robotType_ = declare_parameter<std::string>("robot_type", "a1");

    const auto controllerShare = ament_index_cpp::get_package_share_directory("legged_controllers");
    const std::string defaultGaitFile = controllerShare + "/config/" + robotType_ + "/gait.info";

    gaitFile_ = declare_parameter<std::string>("gait_file", defaultGaitFile);
    commandTimeout_ = declare_parameter<double>("command_timeout", 0.25);
    publishRate_ = declare_parameter<double>("publish_rate", 20);
    maxLinearX_ = declare_parameter<double>("max_linear_x", 0.3);
    maxLinearY_ = declare_parameter<double>("max_linear_y", 0.2);
    maxAngularZ_ = declare_parameter<double>("max_angular_z", 0.2);
  }

  void validateParameters() const
  {
    const auto isPositiveFinite = [](double value) {
        return std::isfinite(value) && value > 0.0;
      };

    if (robotType_.empty()) {
      throw std::invalid_argument("robot_type must not be empty");
    }

    if (gaitFile_.empty()) {
      throw std::invalid_argument("gait_file must not be empty");
    }

    if (!isPositiveFinite(commandTimeout_)) {
      throw std::invalid_argument("command_timeout must be positive and finite");
    }

    if (!isPositiveFinite(publishRate_)) {
      throw std::invalid_argument("publish_rate must be positive and finite");
    }

    if (!isPositiveFinite(maxLinearX_) || !isPositiveFinite(maxLinearY_) ||
      !isPositiveFinite(maxAngularZ_))
    {
      throw std::invalid_argument("velocity limits must be positive and finite");
    }
  }

  void loadGaits()
  {
    if (robotType_ == "b2w") {
      gaitNames_ = {"stance", "drive", "wheel_legged_walk", "wheel_legged_trot", "static_walk",
                    "hybrid_crawl", "hybrid_trot", "trot", "standing_trot", "standing_pace", "pawup"};
      return;
    }
    ocs2::loadData::loadStdVector(gaitFile_, "list", gaitNames_, false);
    if (gaitNames_.empty()) {
      throw std::runtime_error("No gait was found in: " + gaitFile_);
    }
    gaitMap_.clear();

    for (const auto & gaitName : gaitNames_) {
      const auto gaitTemplate = ocs2::legged_robot::loadModeSequenceTemplate(
        gaitFile_, gaitName,
        false);
      const auto result = gaitMap_.emplace(gaitName, gaitTemplate);

      if (!result.second) {
        throw std::runtime_error("Duplicate gait name: " + gaitName);
      }
    }

    if (gaitMap_.find("stance") == gaitMap_.end()) {
      throw std::runtime_error("The gait file does not contain the required 'stance' gait");
    }
  }

  void createPublishers()
  {
    cmdVelPublisher_ = create_publisher<geometry_msgs::msg::Twist>(
      "/cmd_vel",
      rclcpp::QoS(1).reliable());

    gaitPublisher_ = create_publisher<ocs2_ros2_msgs::msg::ModeSchedule>(
      "/legged_robot_mpc_mode_schedule",
      rclcpp::QoS(1).reliable());

    if (robotType_ == "b2w") {
      parameterClient_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "/b2w_ground_truth_wbc");
    }

    const auto statusQos = rclcpp::QoS(1).reliable().transient_local();

    statusPublisher_ = create_publisher<std_msgs::msg::String>(
      "/legged_control_gui/status",
      statusQos);

    availableGaitsPublisher_ = create_publisher<std_msgs::msg::String>(
      "/legged_control_gui/available_gaits",
      statusQos);
  }

  void createSubscriptions()
  {
    gaitSubscription_ = create_subscription<std_msgs::msg::String>(
      "/legged_control_gui/gait_command",
      rclcpp::QoS(10).reliable(),
      std::bind(&CommandBridge::gaitCallback, this, std::placeholders::_1));

    velocitySubscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/legged_control_gui/velocity_command",
      rclcpp::QoS(10).reliable(),
      std::bind(&CommandBridge::velocityCallback, this, std::placeholders::_1));

    stopSubscription_ = create_subscription<std_msgs::msg::Bool>(
      "/legged_control_gui/stop",
      rclcpp::QoS(10).reliable(),
      std::bind(&CommandBridge::stopCallback, this, std::placeholders::_1));
  }

  void createWatchdogTimer()
  {
    const auto timerPeriod = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / publishRate_));
    watchdogTimer_ = create_wall_timer(
      timerPeriod,
      std::bind(&CommandBridge::publishVelocityCommand, this));
  }

  static bool isFiniteTwist(const geometry_msgs::msg::Twist & command)
  {
    return std::isfinite(command.linear.x) &&
           std::isfinite(command.linear.y) &&
           std::isfinite(command.linear.z) &&
           std::isfinite(command.angular.x) &&
           std::isfinite(command.angular.y) &&
           std::isfinite(command.angular.z);
  }

  static std::string normalizeGaitName(std::string gaitName)
  {
    const auto first = gaitName.find_first_not_of(" \t\r\n");

    if (first == std::string::npos) {
      return {};
    }

    const auto last = gaitName.find_last_not_of(" \t\r\n");
    gaitName = gaitName.substr(first, last - first + 1);

    std::transform(
      gaitName.begin(),
      gaitName.end(),
      gaitName.begin(),
      [](unsigned char character) {return static_cast<char>(std::tolower(character));}
    );

    return gaitName;
  }

  void publishStatus(const std::string & status)
  {
    std_msgs::msg::String message;
    message.data = status;
    statusPublisher_->publish(message);
  }

  void publishAvailableGaits()
  {
    std::ostringstream stream;

    for (std::size_t i = 0; i < gaitNames_.size(); ++i) {
      if (i > 0) {
        stream << ",";
      }
      stream << gaitNames_[i];
    }

    std_msgs::msg::String message;
    message.data = stream.str();
    availableGaitsPublisher_->publish(message);
  }

  bool publishGait(const std::string & requestedName)
  {
    const std::string gaitName = normalizeGaitName(requestedName);

    if (gaitName.empty()) {
      publishStatus("ERROR: gait name is empty");
      return false;
    }

    bool stopped = true;

    {
      std::lock_guard<std::mutex> lock(commandMutex_);
      stopped = stopped_;
    }

    if (stopped && gaitName != "stance") {
      publishStatus("ERROR: enable motion before requesting gait=" + gaitName);
      return false;
    }

    if (robotType_ == "b2w") {
      if (std::find(gaitNames_.begin(), gaitNames_.end(), gaitName) == gaitNames_.end()) {
        publishStatus("ERROR: unknown gait=" + gaitName);
        return false;
      }
      if (!parameterClient_->service_is_ready()) {
        publishStatus("ERROR: B2W controller parameter service unavailable");
        return false;
      }
      parameterClient_->set_parameters(
        {rclcpp::Parameter("gait", gaitName)},
        [this, gaitName](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> future) {
          try {
            const auto results = future.get();
            if (results.empty() || !results.front().successful) {
              publishStatus("ERROR: B2W gait rejected=" + gaitName);
              return;
            }
            publishStatus("GAIT_REQUESTED:" + gaitName);
          } catch (const std::exception & error) {
            publishStatus(std::string("ERROR: gait service: ") + error.what());
          }
        });
      return true;
    }

    const auto gaitIterator = gaitMap_.find(gaitName);

    if (gaitIterator == gaitMap_.end()) {
      publishStatus("ERROR: unknown gait=" + gaitName);
      return false;
    }

    const auto gaitMessage =
      ocs2::legged_robot::createModeSequenceTemplateMsg(gaitIterator->second);
    gaitPublisher_->publish(gaitMessage);

    publishStatus("GAIT_REQUESTED:" + gaitName);

    return true;
  }

  void publishZeroVelocity()
  {
    geometry_msgs::msg::Twist zeroCommand;
    cmdVelPublisher_->publish(zeroCommand);
  }

  void gaitCallback(const std_msgs::msg::String::SharedPtr message)
  {
    if (message == nullptr) {
      return;
    }
    publishGait(message->data);
  }

  void velocityCallback(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    if (message == nullptr) {
      return;
    }

    if (!isFiniteTwist(*message)) {
      publishStatus("ERROR: velocity command contains NaN or Inf");
      return;
    }

    geometry_msgs::msg::Twist sanitizedCommand;
    sanitizedCommand.linear.x = std::clamp(message->linear.x, -maxLinearX_, maxLinearX_);
    sanitizedCommand.linear.y = std::clamp(message->linear.y, -maxLinearY_, maxLinearY_);
    sanitizedCommand.linear.z = 0.0;
    sanitizedCommand.angular.x = 0.0;
    sanitizedCommand.angular.y = 0.0;
    sanitizedCommand.angular.z = std::clamp(message->angular.z, -maxAngularZ_, maxAngularZ_);

    {
      std::lock_guard<std::mutex> lock(commandMutex_);

      if (stopped_) {
        return;
      }

      lastVelocityCommand_ = sanitizedCommand;
      lastVelocityCommandTime_ = SteadyClock::now();
      hasVelocityCommand_ = true;
      watchdogTimedOut_ = false;
    }
  }

  void stopCallback(const std_msgs::msg::Bool::SharedPtr message)
  {
    if (message == nullptr) {
      return;
    }

    if (message->data) {
      {
        std::lock_guard<std::mutex> lock(commandMutex_);

        stopped_ = true;
        hasVelocityCommand_ = false;
        watchdogTimedOut_ = false;
        lastVelocityCommand_ = geometry_msgs::msg::Twist();
      }

      publishZeroVelocity();
      publishGait("stance");
      publishStatus("STOPPED");

      return;
    }

    {
      std::lock_guard<std::mutex> lock(commandMutex_);

      stopped_ = false;
      hasVelocityCommand_ = false;
      watchdogTimedOut_ = false;
      lastVelocityCommand_ = geometry_msgs::msg::Twist();
      lastVelocityCommandTime_ = SteadyClock::now();
    }

    publishZeroVelocity();
    publishStatus("ENABLED_WAITING_FOR_COMMAND");
  }

  void publishVelocityCommand()
  {
    geometry_msgs::msg::Twist outputCommand;
    bool reportWatchdogTimeout = false;

    {
      std::lock_guard<std::mutex> lock(commandMutex_);

      if (!stopped_ && hasVelocityCommand_) {
        const double commandAge = std::chrono::duration<double>(
          SteadyClock::now() - lastVelocityCommandTime_).count();

        if (commandAge <= commandTimeout_) {
          outputCommand = lastVelocityCommand_;
        } else {
          hasVelocityCommand_ = false;
          lastVelocityCommand_ = geometry_msgs::msg::Twist();

          if (!watchdogTimedOut_) {
            watchdogTimedOut_ = true;
            reportWatchdogTimeout = true;
          }
        }
      }
    }

    cmdVelPublisher_->publish(outputCommand);

    if (reportWatchdogTimeout) {
      publishStatus("WATCHDOG_TIMEOUT: velocity set to zero");
      RCLCPP_WARN(get_logger(), "Velocity command timed out; publishing zero Twist");
    }
  }

  std::string robotType_;
  std::string gaitFile_;

  double commandTimeout_{0.25};
  double publishRate_{20.0};
  double maxLinearX_{0.3};
  double maxLinearY_{0.2};
  double maxAngularZ_{0.2};

  std::vector<std::string> gaitNames_;
  std::map<std::string, ocs2::legged_robot::ModeSequenceTemplate> gaitMap_;

  std::shared_ptr<rclcpp::AsyncParametersClient> parameterClient_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmdVelPublisher_;
  rclcpp::Publisher<ocs2_ros2_msgs::msg::ModeSchedule>::SharedPtr gaitPublisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr statusPublisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr availableGaitsPublisher_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gaitSubscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocitySubscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stopSubscription_;

  rclcpp::TimerBase::SharedPtr watchdogTimer_;

  geometry_msgs::msg::Twist lastVelocityCommand_;
  SteadyClock::time_point lastVelocityCommandTime_;

  bool hasVelocityCommand_{false};
  bool stopped_{true};
  bool watchdogTimedOut_{false};

  std::mutex commandMutex_;
};

} // namespace legged_control_gui

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<legged_control_gui::CommandBridge>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("legged_control_gui_bridge"), "%s", error.what());

    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
