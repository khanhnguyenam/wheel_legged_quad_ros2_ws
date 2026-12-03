#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "legged_controllers/EffortCommandValidation.h"
#include "legged_controllers/JointStateSnapshot.h"
#include <legged_common/hardware_interface/HybridJointInterface.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <functional>
#include <thread>
#include <set>
#include <string>
#include <vector>

namespace legged {
rclcpp::Node::SharedPtr makeWheelLeggedWbcNode(
    const rclcpp::NodeOptions&, std::function<void(const sensor_msgs::msg::JointState&)>,
    std::shared_ptr<JointStateSnapshot>);

// Receives named feedforward torques and forwards hybrid commands to any
// ros2_control hardware exposing position, velocity, kp, kd and effort.
class JointCommandController final : public controller_interface::ControllerInterface {
  struct Command {
    std::int64_t stamp_ns{-1};
    std::uint64_t sequence{0};
    std::vector<double> effort;
  };
 public:
  ~JointCommandController() override { stopWbc(); }

  controller_interface::CallbackReturn on_init() override {
    try {
      auto_declare<std::vector<std::string>>("joints", {});
      auto_declare<std::vector<double>>("effort_limits", {});
      auto_declare<std::vector<double>>("hold_kp", {});
      auto_declare<std::vector<double>>("hold_kd", {});
      auto_declare<std::string>("command_topic", "~/command");
      auto_declare<double>("command_timeout", 0.05);
      auto_declare<double>("handover_duration", 0.2);
      auto_declare<bool>("internal_wbc", false);
      auto_declare<std::string>("wbc_config", "");
      auto_declare<std::string>("wbc_gait", "wheel_legged_walk");
      auto_declare<bool>("wbc_hybrid", true);
      auto_declare<bool>("wbc_enabled", true);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_node()->get_logger(), "Could not declare joint command parameters: %s", e.what());
      return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    joints_ = get_node()->get_parameter("joints").as_string_array();
    limits_ = get_node()->get_parameter("effort_limits").as_double_array();
    kp_ = get_node()->get_parameter("hold_kp").as_double_array();
    kd_ = get_node()->get_parameter("hold_kd").as_double_array();
    timeout_ = get_node()->get_parameter("command_timeout").as_double();
    handover_ = get_node()->get_parameter("handover_duration").as_double();
    const auto topic = get_node()->get_parameter("command_topic").as_string();
    if (!std::isfinite(timeout_) || timeout_ <= 0. || timeout_ > 3600. ||
        !std::isfinite(handover_) || handover_ < 0. || handover_ > 3600. || topic.empty()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid timeout, handover duration or topic");
      return controller_interface::CallbackReturn::ERROR;
    }
    const auto count = joints_.size();
    if (count == 0 || limits_.size() != count || kp_.size() != count || kd_.size() != count ||
        std::set<std::string>(joints_.begin(), joints_.end()).size() != count ||
        std::any_of(joints_.begin(), joints_.end(), [](const auto& name) { return name.empty(); })) {
      RCLCPP_ERROR(get_node()->get_logger(), "Joint names, limits and gains must be unique and have matching lengths");
      return controller_interface::CallbackReturn::ERROR;
    }
    for (std::size_t i = 0; i < count; ++i) {
      if (!std::isfinite(limits_[i]) || limits_[i] <= 0. || !std::isfinite(kp_[i]) || kp_[i] < 0. ||
          !std::isfinite(kd_[i]) || kd_[i] < 0.) {
        RCLCPP_ERROR(get_node()->get_logger(), "Invalid limit or gain for joint %s", joints_[i].c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    hold_.assign(count, 0.);
    auto accept = [this](const sensor_msgs::msg::JointState& msg) {
      if (!active_.load(std::memory_order_acquire)) return;
      Command command;
      if (!mapEffortCommand(msg, joints_, limits_, command.effort)) return;
      command.stamp_ns = rclcpp::Time(msg.header.stamp).nanoseconds();
      command.sequence = ++received_sequence_;
      buffer_.writeFromNonRT(command);
    };
    if (get_node()->get_parameter("internal_wbc").as_bool()) {
      try {
        if (joints_.size() != JointStateSnapshot::kJointCount) {
          throw std::invalid_argument("Wheel-legged WBC requires 16 configured joints");
        }
        joint_snapshot_ = std::make_shared<JointStateSnapshot>(joints_);
        rclcpp::NodeOptions options;
        const auto config = get_node()->get_parameter("wbc_config").as_string();
        if (!config.empty()) options.arguments({"--ros-args", "--params-file", config});
        options.parameter_overrides({
          rclcpp::Parameter("use_sim_time", get_node()->get_parameter("use_sim_time").as_bool()),
          rclcpp::Parameter("hybrid", get_node()->get_parameter("wbc_hybrid").as_bool()),
          rclcpp::Parameter("gait", get_node()->get_parameter("wbc_gait").as_string()),
          rclcpp::Parameter("controller_enabled", get_node()->get_parameter("wbc_enabled").as_bool())});
        wbc_node_ = makeWheelLeggedWbcNode(options, std::move(accept), joint_snapshot_);
        wbc_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        wbc_executor_->add_node(wbc_node_);
        wbc_thread_ = std::thread([this] { wbc_executor_->spin(); });
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to configure wheel-legged WBC: %s", e.what());
        stopWbc();
        return controller_interface::CallbackReturn::ERROR;
      }
    } else {
      subscription_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
          topic, rclcpp::SensorDataQoS(), std::move(accept));
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    controller_interface::InterfaceConfiguration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto& joint : joints_)
      for (const auto* name : {"position", "velocity", "kp", "kd", "effort"}) config.names.push_back(joint + "/" + name);
    return config;
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    controller_interface::InterfaceConfiguration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto& joint : joints_)
      for (const auto* name : {"position", "velocity"}) config.names.push_back(joint + "/" + name);
    return config;
  }

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    command_index_.clear(); state_index_.clear(); handles_.clear();
    for (const auto& joint : joints_) {
      for (const auto* name : {"position", "velocity", "kp", "kd", "effort"}) {
        const auto full = joint + "/" + name;
        const auto it = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
          [&full](const auto& item) { return item.get_name() == full; });
        if (it == command_interfaces_.end()) return controller_interface::CallbackReturn::ERROR;
        command_index_.push_back(static_cast<std::size_t>(it - command_interfaces_.begin()));
      }
      const auto base = command_index_.size() - 5;
      handles_.emplace_back(command_interfaces_[command_index_[base]], command_interfaces_[command_index_[base+1]],
                            command_interfaces_[command_index_[base+2]], command_interfaces_[command_index_[base+3]],
                            command_interfaces_[command_index_[base+4]]);
      for (const auto* name : {"position", "velocity"}) {
        const auto full = joint + "/" + name;
        const auto it = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
          [&full](const auto& item) { return item.get_name() == full; });
        if (it == state_interfaces_.end()) return controller_interface::CallbackReturn::ERROR;
        state_index_.push_back(static_cast<std::size_t>(it - state_interfaces_.begin()));
      }
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      hold_[i] = state_interfaces_[state_index_[2*i]].get_value();
      if (!std::isfinite(hold_[i])) return controller_interface::CallbackReturn::ERROR;
    }
    buffer_.writeFromNonRT(Command{});
    if (joint_snapshot_) joint_snapshot_->invalidate();
    last_clock_ = -1; last_stamp_ = -1; handover_start_ = -1;
    minimum_sequence_ = received_sequence_.load();
    active_.store(true, std::memory_order_release);
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    active_.store(false, std::memory_order_release);
    if (joint_snapshot_) joint_snapshot_->invalidate();
    for (auto& handle : handles_) handle.setCommand(JointCommand{});
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration&) override {
    const auto now = time.nanoseconds();
    const auto* command = buffer_.readFromRT();
    if (last_clock_ >= 0 && now < last_clock_) {
      minimum_sequence_ = received_sequence_.load();
      last_stamp_ = -1;
      handover_start_ = -1;
      for (std::size_t i = 0; i < joints_.size(); ++i) hold_[i] = state_interfaces_[state_index_[2*i]].get_value();
    }
    last_clock_ = now;
    const auto timeout_ns = static_cast<std::int64_t>(timeout_ * 1e9);
    const bool valid = command && command->effort.size() == joints_.size() && command->sequence > minimum_sequence_ && command->stamp_ns >= 0 &&
        command->stamp_ns >= last_stamp_ && command->stamp_ns <= now && now - command->stamp_ns <= timeout_ns;
    if (valid) {
      last_stamp_ = command->stamp_ns;
      if (handover_start_ < 0) handover_start_ = now;
    } else if (handover_start_ >= 0) {
      for (std::size_t i = 0; i < joints_.size(); ++i) hold_[i] = state_interfaces_[state_index_[2*i]].get_value();
      handover_start_ = -1;
    }
    const double blend = valid ? (handover_ == 0. ? 1. : std::min(1., (now - handover_start_) / (handover_ * 1e9))) : 0.;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const double q = state_interfaces_[state_index_[2*i]].get_value();
      const double dq = state_interfaces_[state_index_[2*i+1]].get_value();
      if (!std::isfinite(q) || !std::isfinite(dq) || !std::isfinite(hold_[i])) {
        if (joint_snapshot_) joint_snapshot_->invalidate();
        for (auto& handle : handles_) handle.setCommand(JointCommand{});
        return controller_interface::return_type::ERROR;
      }
    }
    if (joint_snapshot_) {
      JointStateSnapshot::Sample sample;
      sample.stamp_ns = now;
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        sample.position[i] = state_interfaces_[state_index_[2*i]].get_value();
        sample.velocity[i] = state_interfaces_[state_index_[2*i+1]].get_value();
      }
      joint_snapshot_->publish(sample);
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      handles_[i].setCommand(JointCommand{hold_[i], 0., (1. - blend) * kp_[i],
                                          (1. - blend) * kd_[i], valid ? blend * command->effort[i] : 0.});
    }
    return controller_interface::return_type::OK;
  }
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override {
    active_.store(false, std::memory_order_release);
    stopWbc();
    subscription_.reset();
    return controller_interface::CallbackReturn::SUCCESS;
  }
 private:
  void stopWbc() {
    if (wbc_executor_) wbc_executor_->cancel();
    if (wbc_thread_.joinable()) wbc_thread_.join();
    wbc_executor_.reset();
    wbc_node_.reset();
    joint_snapshot_.reset();
  }
  std::shared_ptr<JointStateSnapshot> joint_snapshot_;
  rclcpp::Node::SharedPtr wbc_node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> wbc_executor_;
  std::thread wbc_thread_;
  std::vector<std::string> joints_;
  std::vector<double> limits_, kp_, kd_, hold_;
  std::vector<std::size_t> command_index_, state_index_;
  std::vector<HybridJointHandle> handles_;
  double timeout_{0.05}, handover_{0.2};
  std::int64_t last_clock_{-1}, last_stamp_{-1}, handover_start_{-1};
  std::atomic_bool active_{false};
  std::atomic<std::uint64_t> received_sequence_{0};
  std::uint64_t minimum_sequence_{0};
  realtime_tools::RealtimeBuffer<Command> buffer_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
};
}  // namespace legged
PLUGINLIB_EXPORT_CLASS(legged::JointCommandController, controller_interface::ControllerInterface)
