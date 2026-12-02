// Preserves the ROS 1 simulated actuator, sensor, and delay behavior on Gazebo Fortress and ROS 2 Humble.

#include "legged_gazebo/LeggedHWSim.h"

#include <legged_common/hardware_interface/JointCommand.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <angles/angles.h>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#ifdef GZ_HEADERS
#include <gz/math/Vector3.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointTransmittedWrench.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#define LEGGED_VECTOR_DOT Dot
#else
#include <ignition/math/Vector3.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/gazebo/components/JointAxis.hh>
#include <ignition/gazebo/components/JointForceCmd.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointPositionReset.hh>
#include <ignition/gazebo/components/JointTransmittedWrench.hh>
#include <ignition/gazebo/components/JointType.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#define LEGGED_VECTOR_DOT Dot
#endif

namespace {

struct HybridJointCommand {
  rclcpp::Time stamp;
  double position{};
  double velocity{};
  double kp{};
  double kd{};
  double effort{};
};

struct JointData {
  std::string name;
  sim::Entity entity{sim::kNullEntity};
  sdf::JointType type{sdf::JointType::INVALID};
  sdf::JointAxis axis;
  double position{};
  double initialPosition{};
  double velocity{};
  double effort{};
  double appliedEffort{};
  double positionCommand{};
  double velocityCommand{};
  double kpCommand{};
  double kdCommand{};
  double effortCommand{};
  double effortMin{-std::numeric_limits<double>::infinity()};
  double effortMax{std::numeric_limits<double>::infinity()};
  std::deque<HybridJointCommand> commandBuffer;
};

struct InterfaceValue {
  std::string name;
  double value{};
};

struct SensorData {
  std::string name;
  sim::Entity entity{sim::kNullEntity};
  bool imu{};
  std::vector<sim::Entity> contactCollisions;
  std::vector<InterfaceValue> interfaces;
  std::unordered_map<std::string, size_t> index;
};

double initialValue(const hardware_interface::InterfaceInfo& interfaceInfo) {
  if (interfaceInfo.initial_value.empty()) {
    return 0.0;
  }
  return std::stod(interfaceInfo.initial_value);
}

void setSensorValue(SensorData& sensor, const std::string& interfaceName, double value) {
  const auto iterator = sensor.index.find(interfaceName);
  if (iterator != sensor.index.end()) {
    sensor.interfaces[iterator->second].value = value;
  }
}

}  // namespace

namespace legged {

class LeggedHWSimPrivate {
 public:
  sim::EntityComponentManager* ecm{};
  std::vector<JointData> joints;
  std::vector<SensorData> sensors;
  std::vector<hardware_interface::StateInterface> stateInterfaces;
  std::vector<hardware_interface::CommandInterface> commandInterfaces;
  double delay{};
  bool firstRead{true};
  rclcpp::Time lastWriteTime{};
};

LeggedHWSim::LeggedHWSim() = default;
LeggedHWSim::~LeggedHWSim() = default;

CallbackReturn LeggedHWSim::on_init(const hardware_interface::HardwareInfo& systemInfo) {
  return hardware_interface::SystemInterface::on_init(systemInfo);
}

CallbackReturn LeggedHWSim::on_configure(const rclcpp_lifecycle::State&) {
  return CallbackReturn::SUCCESS;
}

CallbackReturn LeggedHWSim::on_activate(const rclcpp_lifecycle::State&) {
  data_->firstRead = true;
  for (auto& joint : data_->joints) {
    joint.positionCommand = joint.position;
    joint.velocityCommand = joint.velocity;
    joint.kpCommand = 0.0;
    joint.kdCommand = 0.0;
    joint.effortCommand = 0.0;
    joint.commandBuffer.clear();
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn LeggedHWSim::on_deactivate(const rclcpp_lifecycle::State&) {
  for (auto& joint : data_->joints) {
    joint.kpCommand = 0.0;
    joint.kdCommand = 0.0;
    joint.effortCommand = 0.0;
    data_->ecm->SetComponentData<sim::components::JointForceCmd>(joint.entity, {0.0});
  }
  return CallbackReturn::SUCCESS;
}

bool LeggedHWSim::initSim(rclcpp::Node::SharedPtr& modelNode,
                          std::map<std::string, sim::Entity>& enabledJoints,
                          const hardware_interface::HardwareInfo& hardwareInfo,
                          sim::EntityComponentManager& ecm,
                          int&) {
  data_ = std::make_unique<LeggedHWSimPrivate>();
  data_->ecm = &ecm;
  nh_ = modelNode;

  const auto delayIterator = hardwareInfo.hardware_parameters.find("command_delay");
  if (delayIterator != hardwareInfo.hardware_parameters.end()) {
    data_->delay = std::stod(delayIterator->second);
  }
  if (!std::isfinite(data_->delay) || data_->delay < 0.0) {
    RCLCPP_ERROR(nh_->get_logger(), "command_delay must be finite and non-negative");
    return false;
  }

  data_->joints.resize(hardwareInfo.joints.size());
  for (size_t jointIndex = 0; jointIndex < hardwareInfo.joints.size(); ++jointIndex) {
    const auto& jointInfo = hardwareInfo.joints[jointIndex];
    auto& joint = data_->joints[jointIndex];
    joint.name = jointInfo.name;

    const auto entityIterator = enabledJoints.find(joint.name);
    if (entityIterator == enabledJoints.end()) {
      RCLCPP_ERROR(nh_->get_logger(), "Joint '%s' is missing from the Gazebo model", joint.name.c_str());
      return false;
    }
    joint.entity = entityIterator->second;
    const auto* type = ecm.Component<sim::components::JointType>(joint.entity);
    const auto* axis = ecm.Component<sim::components::JointAxis>(joint.entity);
    if (type == nullptr || axis == nullptr) {
      RCLCPP_ERROR(nh_->get_logger(), "Joint '%s' has no type or axis component", joint.name.c_str());
      return false;
    }
    joint.type = type->Data();
    joint.axis = axis->Data();

    if (!ecm.EntityHasComponentType(joint.entity, sim::components::JointPosition().TypeId())) {
      ecm.CreateComponent(joint.entity, sim::components::JointPosition());
    }
    if (!ecm.EntityHasComponentType(joint.entity, sim::components::JointTransmittedWrench().TypeId())) {
      ecm.CreateComponent(joint.entity, sim::components::JointTransmittedWrench());
    }
    if (!ecm.EntityHasComponentType(joint.entity, sim::components::JointForceCmd().TypeId())) {
      ecm.CreateComponent(joint.entity, sim::components::JointForceCmd({0.0}));
    }

    for (const auto& stateInfo : jointInfo.state_interfaces) {
      double* value = nullptr;
      if (stateInfo.name == hardware_interface::HW_IF_POSITION) {
        value = &joint.position;
      } else if (stateInfo.name == hardware_interface::HW_IF_VELOCITY) {
        value = &joint.velocity;
      } else if (stateInfo.name == hardware_interface::HW_IF_EFFORT) {
        value = &joint.effort;
      } else if (stateInfo.name == "applied_effort") {
        value = &joint.appliedEffort;
      } else {
        RCLCPP_ERROR(nh_->get_logger(), "Unsupported state interface '%s/%s'",
                     joint.name.c_str(), stateInfo.name.c_str());
        return false;
      }
      *value = initialValue(stateInfo);
      data_->stateInterfaces.emplace_back(joint.name, stateInfo.name, value);
    }
    joint.initialPosition = joint.position;
    const std::vector<double> resetPosition{joint.initialPosition};
    if (ecm.EntityHasComponentType(joint.entity, sim::components::JointPositionReset().TypeId())) {
      ecm.SetComponentData<sim::components::JointPositionReset>(joint.entity, resetPosition);
    } else {
      ecm.CreateComponent(joint.entity, sim::components::JointPositionReset(resetPosition));
    }

    for (const auto& commandInfo : jointInfo.command_interfaces) {
      double* value = nullptr;
      if (commandInfo.name == hardware_interface::HW_IF_POSITION) {
        value = &joint.positionCommand;
      } else if (commandInfo.name == hardware_interface::HW_IF_VELOCITY) {
        value = &joint.velocityCommand;
      } else if (commandInfo.name == "kp") {
        value = &joint.kpCommand;
      } else if (commandInfo.name == "kd") {
        value = &joint.kdCommand;
      } else if (commandInfo.name == hardware_interface::HW_IF_EFFORT) {
        value = &joint.effortCommand;
        if (commandInfo.min.empty() || commandInfo.max.empty()) {
          RCLCPP_ERROR(nh_->get_logger(), "Effort limits are missing for joint '%s'", joint.name.c_str());
          return false;
        }
        joint.effortMin = std::stod(commandInfo.min);
        joint.effortMax = std::stod(commandInfo.max);
        if (!std::isfinite(joint.effortMin) || !std::isfinite(joint.effortMax) ||
            joint.effortMin >= joint.effortMax) {
          RCLCPP_ERROR(nh_->get_logger(), "Invalid effort limits [%.3f, %.3f] for joint '%s'",
                       joint.effortMin, joint.effortMax, joint.name.c_str());
          return false;
        }
      } else {
        RCLCPP_ERROR(nh_->get_logger(), "Unsupported command interface '%s/%s'",
                     joint.name.c_str(), commandInfo.name.c_str());
        return false;
      }
      data_->commandInterfaces.emplace_back(joint.name, commandInfo.name, value);
    }
  }

  data_->sensors.reserve(hardwareInfo.sensors.size());
  const auto* modelParent = data_->joints.empty() ? nullptr :
      ecm.Component<sim::components::ParentEntity>(data_->joints.front().entity);
  for (const auto& sensorInfo : hardwareInfo.sensors) {
    SensorData sensor;
    sensor.name = sensorInfo.name;
    sensor.imu = sensor.name == "base_imu";
    sensor.interfaces.reserve(sensorInfo.state_interfaces.size());
    for (const auto& stateInfo : sensorInfo.state_interfaces) {
      sensor.index.emplace(stateInfo.name, sensor.interfaces.size());
      sensor.interfaces.push_back({stateInfo.name, initialValue(stateInfo)});
    }

    if (sensor.imu) {
      sensor.entity = ecm.EntityByComponents(sim::components::Name(sensor.name), sim::components::Link());
      if (sensor.entity == sim::kNullEntity) {
        sensor.entity = ecm.EntityByComponents(sim::components::Name("base"), sim::components::Link());
      }
      if (sensor.entity == sim::kNullEntity) {
        RCLCPP_ERROR(nh_->get_logger(), "Neither base_imu nor base link exists in Gazebo");
        return false;
      }
      sim::Link(sensor.entity).EnableVelocityChecks(ecm);
      sim::Link(sensor.entity).EnableAccelerationChecks(ecm);
    } else {
      if (modelParent == nullptr) {
        RCLCPP_ERROR(nh_->get_logger(), "Could not determine the robot model for contact sensors");
        return false;
      }
      const auto links = ecm.ChildrenByComponents(modelParent->Data(), sim::components::Link(),
                                                 sim::components::Name(sensor.name));
      if (links.size() == 1) {
        sensor.contactCollisions = ecm.ChildrenByComponents(links.front(), sim::components::Collision());
      }
      if (sensor.contactCollisions.empty()) {
        RCLCPP_ERROR(nh_->get_logger(), "No collision geometry for contact sensor '%s'", sensor.name.c_str());
        return false;
      }
      for (const auto entity : sensor.contactCollisions) {
        if (ecm.Component<sim::components::ContactSensorData>(entity) == nullptr) {
          ecm.CreateComponent(entity, sim::components::ContactSensorData());
        }
      }
    }
    data_->sensors.push_back(std::move(sensor));
  }

  for (auto& sensor : data_->sensors) {
    for (auto& interface : sensor.interfaces) {
      data_->stateInterfaces.emplace_back(sensor.name, interface.name, &interface.value);
    }
  }

  RCLCPP_INFO(nh_->get_logger(),
              "Loaded LeggedHWSim with %zu joints, %zu sensors, and %.4f s command delay",
              data_->joints.size(), data_->sensors.size(), data_->delay);
  return true;
}

std::vector<hardware_interface::StateInterface> LeggedHWSim::export_state_interfaces() {
  return std::move(data_->stateInterfaces);
}

std::vector<hardware_interface::CommandInterface> LeggedHWSim::export_command_interfaces() {
  return std::move(data_->commandInterfaces);
}

hardware_interface::return_type LeggedHWSim::read(const rclcpp::Time& time,
                                                   const rclcpp::Duration& period) {
  const double dt = period.seconds();
  if (!(dt > 0.0)) {
    return hardware_interface::return_type::OK;
  }

  for (auto& joint : data_->joints) {
    const auto* positions = data_->ecm->Component<sim::components::JointPosition>(joint.entity);
    if (positions == nullptr || positions->Data().empty()) {
      return hardware_interface::return_type::ERROR;
    }
    const double position = positions->Data()[0];
    joint.velocity = data_->firstRead ? 0.0 :
        (joint.type == sdf::JointType::PRISMATIC
             ? (position - joint.position) / dt
             : angles::shortest_angular_distance(joint.position, position) / dt);
    joint.position = position;

    const auto* wrench = data_->ecm->Component<sim::components::JointTransmittedWrench>(joint.entity);
    if (wrench != nullptr) {
      const auto vector = joint.type == sdf::JointType::PRISMATIC
          ? ignition::math::Vector3d(wrench->Data().force().x(), wrench->Data().force().y(), wrench->Data().force().z())
          : ignition::math::Vector3d(wrench->Data().torque().x(), wrench->Data().torque().y(), wrench->Data().torque().z());
      joint.effort = vector.LEGGED_VECTOR_DOT(
          ignition::math::Vector3d(joint.axis.Xyz()[0], joint.axis.Xyz()[1], joint.axis.Xyz()[2]));
    }

    joint.positionCommand = joint.position;
    joint.velocityCommand = joint.velocity;
    joint.kpCommand = 0.0;
    joint.kdCommand = 0.0;
    joint.effortCommand = 0.0;
  }
  data_->firstRead = false;

  for (auto& sensor : data_->sensors) {
    if (sensor.imu) {
      const auto pose = sim::worldPose(sensor.entity, *data_->ecm);
      const sim::Link link(sensor.entity);
      const auto angularVelocityWorld = link.WorldAngularVelocity(*data_->ecm);
      const auto linearAccelerationWorld = link.WorldLinearAcceleration(*data_->ecm);
      if (!angularVelocityWorld || !linearAccelerationWorld) {
        continue;
      }
      const auto angularVelocity = pose.Rot().RotateVectorReverse(*angularVelocityWorld);
      const ignition::math::Vector3d gravity(0.0, 0.0, -9.81);
      const auto linearAcceleration =
          pose.Rot().RotateVectorReverse(*linearAccelerationWorld - gravity);

      setSensorValue(sensor, "orientation.x", pose.Rot().X());
      setSensorValue(sensor, "orientation.y", pose.Rot().Y());
      setSensorValue(sensor, "orientation.z", pose.Rot().Z());
      setSensorValue(sensor, "orientation.w", pose.Rot().W());
      setSensorValue(sensor, "angular_velocity.x", angularVelocity.X());
      setSensorValue(sensor, "angular_velocity.y", angularVelocity.Y());
      setSensorValue(sensor, "angular_velocity.z", angularVelocity.Z());
      setSensorValue(sensor, "linear_acceleration.x", linearAcceleration.X());
      setSensorValue(sensor, "linear_acceleration.y", linearAcceleration.Y());
      setSensorValue(sensor, "linear_acceleration.z", linearAcceleration.Z());
    } else {
      // The Fortress transport sensor publishes collisions only when present.
      // Read the current physics step so a lifted foot clears contact immediately.
      const bool inContact = std::any_of(sensor.contactCollisions.begin(), sensor.contactCollisions.end(),
          [this](const auto entity) {
            const auto* contacts = data_->ecm->Component<sim::components::ContactSensorData>(entity);
            return contacts != nullptr && contacts->Data().contact_size() > 0;
          });
      setSensorValue(sensor, "contact", inContact ? 1.0 : 0.0);
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type LeggedHWSim::write(const rclcpp::Time& time,
                                                    const rclcpp::Duration& period) {
  if (data_->lastWriteTime.nanoseconds() > 0 && time < data_->lastWriteTime) {
    for (auto& joint : data_->joints) {
      joint.commandBuffer.clear();
    }
  }
  data_->lastWriteTime = time;
  const auto delay = rclcpp::Duration::from_seconds(data_->delay);

  for (auto& joint : data_->joints) {
    auto& buffer = joint.commandBuffer;
    while (!buffer.empty() && buffer.back().stamp + delay < time) {
      buffer.pop_back();
    }
    buffer.push_front({time, joint.positionCommand, joint.velocityCommand,
                       joint.kpCommand, joint.kdCommand, joint.effortCommand});
    const auto& command = buffer.back();
    const JointCommand jointCommand{command.position, command.velocity, command.kp, command.kd, command.effort};
    const double effort = jointEffort(jointCommand, joint.position, joint.velocity);
    const double limitedEffort = std::isfinite(effort)
                                     ? std::clamp(effort, joint.effortMin, joint.effortMax)
                                     : 0.0;
    data_->ecm->SetComponentData<sim::components::JointForceCmd>(joint.entity, {limitedEffort});
    joint.appliedEffort = limitedEffort;
  }
  (void)period;
  return hardware_interface::return_type::OK;
}

}  // namespace legged

PLUGINLIB_EXPORT_CLASS(legged::LeggedHWSim, gz_ros2_control::GazeboSimSystemInterface)
