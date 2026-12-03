#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocity.hh>

#include <legged_common/hardware_interface/JointCommand.h>

#include <geometry_msgs/msg/pose_array.hpp>
#include <legged_interface/msg/contact_probabilities.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace legged_gazebo {
namespace sim = gz::sim;
namespace comp = sim::components;
using JointState = sensor_msgs::msg::JointState;
using Contacts = legged_interface::msg::ContactProbabilities;
using PoseArray = geometry_msgs::msg::PoseArray;
using Odometry = nav_msgs::msg::Odometry;

class B2WActuatorSystem final : public sim::System, public sim::ISystemConfigure,
                                public sim::ISystemPreUpdate, public sim::ISystemPostUpdate {
 public:
  ~B2WActuatorSystem() override {
    if (executor_) {
      executor_->cancel();
    }
    if (context_ && context_->is_valid()) {
      context_->shutdown("B2W actuator unloaded");
    }
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  void Configure(const sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 sim::EntityComponentManager& ecm, sim::EventManager&) override {
    actuate_ = sdf->Get<bool>("actuate", true).first;
    sim::Model model(entity);
    static constexpr std::array<const char*, 4> legs{"FR", "FL", "RR", "RL"};
    static constexpr std::array<const char*, 4> parts{"hip", "thigh", "calf", "foot"};
    base_ = model.LinkByName(ecm, "base_link");
    if (base_ == sim::kNullEntity) {
      throw std::runtime_error("B2W base_link is missing");
    }
    sim::Link(base_).EnableVelocityChecks(ecm);
    for (std::size_t leg = 0; leg < legs.size(); ++leg) {
      const auto foot = model.LinkByName(ecm, std::string(legs[leg]) + "_foot");
      collisions_[leg] = ecm.ChildrenByComponents(foot, comp::Collision());
      if (collisions_[leg].empty()) {
        throw std::runtime_error("B2W foot collision is missing");
      }
      for (const auto collision : collisions_[leg]) {
        if (!ecm.Component<comp::ContactSensorData>(collision)) {
          ecm.CreateComponent(collision, comp::ContactSensorData());
        }
      }
      for (std::size_t part = 0; part < parts.size(); ++part) {
        const auto i = 4 * leg + part;
        names_[i] = std::string(legs[leg]) + "_" + parts[part] + "_joint";
        joints_[i] = model.JointByName(ecm, names_[i]);
        if (joints_[i] == sim::kNullEntity) {
          throw std::runtime_error("Missing B2W joint " + names_[i]);
        }
        nominal_[i] = part == 1 ? 0.8 : (part == 2 ? -1.6 : 0.0);
        limits_[i] = part == 2 ? 320.0 : (part == 3 ? 20.0 : 200.0);
        if (!ecm.Component<comp::JointPosition>(joints_[i])) {
          ecm.CreateComponent(joints_[i], comp::JointPosition());
        }
        if (!ecm.Component<comp::JointVelocity>(joints_[i])) {
          ecm.CreateComponent(joints_[i], comp::JointVelocity());
        }
        if (!ecm.Component<comp::JointForceCmd>(joints_[i])) {
          ecm.CreateComponent(joints_[i], comp::JointForceCmd({0.0}));
        }
        if (actuate_) ecm.CreateComponent(joints_[i], comp::JointPositionReset({nominal_[i]}));
      }
    }
    hold_ = nominal_;
    legKp_ = sdf->Get<double>("leg_kp", 1800.).first;
    legKd_ = sdf->Get<double>("leg_kd", 80.).first;
    wheelKp_ = sdf->Get<double>("wheel_kp", 35.).first;
    wheelKd_ = sdf->Get<double>("wheel_kd", 2.).first;
    for (const double value : {legKp_, legKd_, wheelKp_, wheelKd_}) {
      if (!std::isfinite(value) || value < 0.) {
        throw std::invalid_argument("Invalid B2W actuator gain");
      }
    }

    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("b2w_fortress_actuator",
                                           rclcpp::NodeOptions().context(context_));
    const auto qos = rclcpp::SensorDataQoS();
    if (actuate_) jointPub_ = node_->create_publisher<JointState>("/joint_states", qos);
    contactPub_ = node_->create_publisher<Contacts>("/contact_probabilities", qos);
    terrainPub_ = node_->create_publisher<PoseArray>("/terrain/contact_points", qos);
    standardOdomPub_ = node_->create_publisher<Odometry>("/state/odometry", rclcpp::QoS(10));
    if (actuate_) torqueSub_ = node_->create_subscription<JointState>(
        "/joint_command", qos, [this](const JointState& msg) {
          if (msg.name.size() != names_.size() || msg.effort.size() != names_.size() ||
              !std::equal(names_.begin(), names_.end(), msg.name.begin()) ||
              msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000) {
            return;
          }
          for (std::size_t i = 0; i < names_.size(); ++i) {
            if (!std::isfinite(msg.effort[i]) || std::abs(msg.effort[i]) > limits_[i] + 1e-6) {
              return;
            }
          }
          const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
          std::lock_guard<std::mutex> lock(commandMutex_);
          if (stamp > commandStamp_ && stamp <= clock_ && clock_ - stamp <= kTimeout) {
            std::copy(msg.effort.begin(), msg.effort.end(), torque_.begin());
            commandStamp_ = stamp;
          }
        });
    auto options = rclcpp::ExecutorOptions{};
    options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
    executor_->add_node(node_);
    thread_ = std::thread([this] { executor_->spin(); });
  }

  void PreUpdate(const sim::UpdateInfo& info, sim::EntityComponentManager& ecm) override {
    if (!node_ || info.paused || !actuate_) return;
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (!readJoints(ecm, position_, velocity_)) return;

    std::array<double, 16> torque;
    double blend = 0.;
    {
      std::lock_guard<std::mutex> lock(commandMutex_);
      if (stamp < clock_) {
        commandStamp_ = -1;
        handover_ = -1;
        lastPublish_ = -1;
        hold_ = nominal_;
        for (std::size_t i = 0; i < joints_.size(); ++i) {
          ecm.SetComponentData<comp::JointPositionReset>(joints_[i], {nominal_[i]});
        }
      }
      clock_ = stamp;
      if (commandStamp_ >= 0 && stamp - commandStamp_ <= kTimeout) {
        if (handover_ < 0) handover_ = stamp;
        blend = std::min(1., (stamp - handover_) / 200000000.);
      } else if (handover_ >= 0) {
        hold_ = position_;
        handover_ = -1;
      }
      torque = torque_;
    }

    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const bool wheel = i % 4 == 3;
      const legged::JointCommand holdCommand{hold_[i], 0.0, wheel ? wheelKp_ : legKp_,
                                             wheel ? wheelKd_ : legKd_, 0.0};
      const double holdEffort = legged::jointEffort(holdCommand, position_[i], velocity_[i]);
      const double effort = (1. - blend) * holdEffort + blend * torque[i];
      applied_[i] = std::isfinite(effort) ? std::clamp(effort, -limits_[i], limits_[i]) : 0.;
      ecm.SetComponentData<comp::JointForceCmd>(joints_[i], {applied_[i]});
    }
  }

  void PostUpdate(const sim::UpdateInfo& info, const sim::EntityComponentManager& ecm) override {
    if (!node_ || info.paused) return;
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (lastPublish_ >= 0 && stamp - lastPublish_ < 5000000) return;
    if (!readJoints(ecm, position_, velocity_)) return;
    const sim::Link base(base_);
    const auto linear = base.WorldLinearVelocity(ecm);
    const auto angular = base.WorldAngularVelocity(ecm);
    if (!linear || !angular) return;

    JointState joint;
    joint.header.stamp = rclcpp::Time(stamp, RCL_ROS_TIME);
    joint.name.assign(names_.begin(), names_.end());
    joint.position.assign(position_.begin(), position_.end());
    joint.velocity.assign(velocity_.begin(), velocity_.end());
    joint.effort.assign(applied_.begin(), applied_.end());

    Odometry odom;
    odom.header = joint.header;
    odom.header.frame_id = "world";
    odom.child_frame_id = "base_link";
    const auto pose = sim::worldPose(base_, ecm);
    odom.pose.pose.position.x = pose.Pos().X();
    odom.pose.pose.position.y = pose.Pos().Y();
    odom.pose.pose.position.z = pose.Pos().Z();
    odom.pose.pose.orientation.x = pose.Rot().X();
    odom.pose.pose.orientation.y = pose.Rot().Y();
    odom.pose.pose.orientation.z = pose.Rot().Z();
    odom.pose.pose.orientation.w = pose.Rot().W();
    odom.twist.twist.linear.x = linear->X();
    odom.twist.twist.linear.y = linear->Y();
    odom.twist.twist.linear.z = linear->Z();
    odom.twist.twist.angular.x = angular->X();
    odom.twist.twist.angular.y = angular->Y();
    odom.twist.twist.angular.z = angular->Z();

    Contacts contact;
    contact.header.stamp = odom.header.stamp;
    contact.leg_names = {"right_front", "left_front", "right_rear", "left_rear"};
    PoseArray terrain;
    terrain.header = odom.header;
    for (std::size_t i = 0; i < collisions_.size(); ++i) {
      geometry_msgs::msg::Pose centroid;
      centroid.orientation.w = 1.;
      std::size_t count = 0;
      for (const auto collision : collisions_[i]) {
        const auto* data = ecm.Component<comp::ContactSensorData>(collision);
        if (!data) continue;
        if (data->Data().contact_size() > 0) contact.probability[i] = 1.;
        for (const auto& collisionData : data->Data().contact()) {
          for (const auto& point : collisionData.position()) {
            centroid.position.x += point.x();
            centroid.position.y += point.y();
            centroid.position.z += point.z();
            ++count;
          }
        }
      }
      if (count > 0) {
        centroid.position.x /= count;
        centroid.position.y /= count;
        centroid.position.z /= count;
        terrain.poses.push_back(centroid);
      }
    }

    lastPublish_ = stamp;
    // ROS odometry expresses twist in the body child frame.
    Odometry standardOdom = odom;
    const auto linearBody = pose.Rot().RotateVectorReverse(*linear);
    const auto angularBody = pose.Rot().RotateVectorReverse(*angular);
    standardOdom.twist.twist.linear.x = linearBody.X();
    standardOdom.twist.twist.linear.y = linearBody.Y();
    standardOdom.twist.twist.linear.z = linearBody.Z();
    standardOdom.twist.twist.angular.x = angularBody.X();
    standardOdom.twist.twist.angular.y = angularBody.Y();
    standardOdom.twist.twist.angular.z = angularBody.Z();
    standardOdomPub_->publish(standardOdom);
    contactPub_->publish(contact);
    terrainPub_->publish(terrain);
    if (actuate_) jointPub_->publish(joint);
  }

 private:
  bool readJoints(const sim::EntityComponentManager& ecm, std::array<double, 16>& position,
                  std::array<double, 16>& velocity) const {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto* q = ecm.Component<comp::JointPosition>(joints_[i]);
      const auto* dq = ecm.Component<comp::JointVelocity>(joints_[i]);
      if (!q || !dq || q->Data().empty() || dq->Data().empty()) return false;
      position[i] = q->Data().front();
      velocity[i] = dq->Data().front();
    }
    return true;
  }

  static constexpr std::int64_t kTimeout = 50000000;
  bool actuate_{true};
  sim::Entity base_{sim::kNullEntity};
  std::array<sim::Entity, 16> joints_{};
  std::array<std::vector<sim::Entity>, 4> collisions_;
  std::array<std::string, 16> names_;
  std::array<double, 16> limits_{}, nominal_{}, hold_{}, position_{}, velocity_{}, applied_{}, torque_{};
  double legKp_{}, legKd_{}, wheelKp_{}, wheelKd_{};
  std::mutex commandMutex_;
  std::int64_t clock_{-1}, commandStamp_{-1}, handover_{-1}, lastPublish_{-1};
  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  rclcpp::Publisher<JointState>::SharedPtr jointPub_;
  rclcpp::Publisher<Odometry>::SharedPtr standardOdomPub_;
  rclcpp::Publisher<Contacts>::SharedPtr contactPub_;
  rclcpp::Publisher<PoseArray>::SharedPtr terrainPub_;
  rclcpp::Subscription<JointState>::SharedPtr torqueSub_;
};

}  // namespace legged_gazebo

IGNITION_ADD_PLUGIN(legged_gazebo::B2WActuatorSystem, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
