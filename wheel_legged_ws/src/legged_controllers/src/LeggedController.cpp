// Ports the original ROS 1 controller loop to the ROS 2 controller lifecycle without changing its control mathematics.

#include <pinocchio/multibody/model.hpp>

#include "legged_controllers/LeggedController.h"

#include <chrono>
#include <algorithm>
#include <exception>
#include <stdexcept>
#include <utility>

#include <angles/angles.h>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/thread_support/ExecuteAndSleep.h>
#include <ocs2_core/thread_support/SetThreadPriority.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>
#include <ocs2_legged_robot_ros/ocs2_legged_robot_ros/gait/GaitReceiver.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_ros2_interfaces/common/RosMsgConversions.h>
#include <ocs2_ros2_interfaces/synchronized_module/RosReferenceManager.h>
#include <ocs2_sqp/SqpMpc.h>
#include <pluginlib/class_list_macros.hpp>

#include <legged_estimation/FromTopiceEstimate.h>
#include <legged_estimation/LinearKalmanFilter.h>
#include <legged_wbc/HierarchicalWbc.h>

#include "legged_controllers/RobotResourceResolver.h"
#include <legged_interface/JointModelMapping.hpp>

namespace {

std::vector<std::string> defaultJointNames() {
  return {"LF_HAA", "LF_HFE", "LF_KFE", "LH_HAA", "LH_HFE", "LH_KFE",
          "RF_HAA", "RF_HFE", "RF_KFE", "RH_HAA", "RH_HFE", "RH_KFE"};
}

std::vector<std::string> imuInterfaceNames(const std::string& imuName) {
  std::vector<std::string> names = {
      imuName + "/orientation.x", imuName + "/orientation.y", imuName + "/orientation.z",
      imuName + "/orientation.w", imuName + "/angular_velocity.x", imuName + "/angular_velocity.y",
      imuName + "/angular_velocity.z", imuName + "/linear_acceleration.x",
      imuName + "/linear_acceleration.y", imuName + "/linear_acceleration.z"};
  for (const auto* covariance : {"orientation_covariance", "angular_velocity_covariance", "linear_acceleration_covariance"}) {
    for (size_t i = 0; i < 9; ++i) {
      names.push_back(imuName + "/" + covariance + "." + std::to_string(i));
    }
  }
  return names;
}

template <typename Interface>
Interface& interfaceByName(std::vector<Interface>& interfaces, const std::string& name) {
  const auto iterator = std::find_if(interfaces.begin(), interfaces.end(),
                                     [&name](const auto& interface) { return interface.get_name() == name; });
  if (iterator == interfaces.end()) {
    throw std::runtime_error("Required ros2_control interface is missing: " + name);
  }
  return *iterator;
}

}  // namespace

namespace legged {

LeggedController::~LeggedController() {
  stopThreads();
}

controller_interface::CallbackReturn LeggedController::on_init() {
  try {
    auto_declare<std::string>("robot_type", "a1");
    auto_declare<std::string>(
      "description_package",
      "legged_unitree_description");
    auto_declare<std::string>("urdf_relative_path", "");
    auto_declare<std::string>("task_file", "");
    auto_declare<std::string>("urdf_file", "");
    auto_declare<std::string>("reference_file", "");
    auto_declare<std::vector<std::string>>("joint_names", defaultJointNames());
    auto_declare<std::string>("imu_name", "base_imu");
    auto_declare<double>("joint_kd", 3.0);
    auto_declare<std::string>("contact_source", "gazebo");
    auto_declare<double>("ncdm.minimum_vertical_force", 5.0);
    auto_declare<double>("ncdm.leave_vertical_force", 0.0);
    auto_declare<double>("ncdm.friction_mean", 1.0);
    auto_declare<double>("ncdm.friction_stddev", 0.25);
    auto_declare<double>("ncdm.enter_probability", 0.45);
    auto_declare<double>("ncdm.leave_probability", 0.35);
    auto_declare<int>("ncdm.diagnostics_rate_hz", 50);
  } catch (const std::exception& error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameter declaration failed: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration LeggedController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto& joint : jointNames_) {
    config.names.push_back(joint + "/" + kPositionCommandInterface);
    config.names.push_back(joint + "/" + kVelocityCommandInterface);
    config.names.push_back(joint + "/" + kKpCommandInterface);
    config.names.push_back(joint + "/" + kKdCommandInterface);
    config.names.push_back(joint + "/" + kEffortCommandInterface);
  }
  return config;
}

controller_interface::InterfaceConfiguration LeggedController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto& joint : jointNames_) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  for (const auto& contact : contactNames_) {
    config.names.push_back(contact + "/" + kContactStateInterface);
  }
  if (pointFootContact_) {
    for (const auto& joint : jointNames_) {
      config.names.push_back(joint + "/applied_effort");
    }
  }
  const auto imuNames = imuInterfaceNames(imuName_);
  config.names.insert(config.names.end(), imuNames.begin(), imuNames.end());
  return config;
}

controller_interface::CallbackReturn LeggedController::on_configure(const rclcpp_lifecycle::State&) {
  try {
    stopThreads();
    const auto node = get_node();
    const auto robotType = node->get_parameter("robot_type").as_string();

    const auto files = resolveRobotResourceFiles(
        robotType,
        node->get_parameter("description_package").as_string(),
        node->get_parameter("urdf_relative_path").as_string(),
        node->get_parameter("task_file").as_string(),
        node->get_parameter("reference_file").as_string(),
        node->get_parameter("urdf_file").as_string());

    const auto& taskFile = files.task;
    const auto& referenceFile = files.reference;
    const auto& urdfFile = files.urdf;

    jointNames_ = node->get_parameter("joint_names").as_string_array();
    imuName_ = node->get_parameter("imu_name").as_string();
    jointKd_ = node->get_parameter("joint_kd").as_double();
    if (jointNames_.size() != 12) {
      throw std::invalid_argument("joint_names must contain the 12 actuated joints in Pinocchio order");
    }

    bool verbose = false;
    loadData::loadCppDataType(taskFile, "legged_robot_interface.verbose", verbose);
    setupLeggedInterface(taskFile, urdfFile, referenceFile, verbose);
    const auto& pinocchioModel = leggedInterface_->getPinocchioInterface().getModel();
    resolveJointIds(pinocchioModel, jointNames_.begin(), jointNames_.end(), true);
    contactNames_ = leggedInterface_->modelSettings().contactNames3DoF;
    if (contactNames_.size() != 4) {
      throw std::runtime_error("The controller requires exactly four 3-DoF contacts");
    }

    // Keep measured ros2_control states on /joint_states. OCS2 visualization
    // publishes the optimized trajectory separately so robot_state_publisher
    // never receives two clocks on the same topic.
    rclcpp::NodeOptions transportOptions;
    transportOptions.arguments({"--ros-args", "-r",
                                "/joint_states:=/legged_robot/optimized_joint_states"});
    transportNode_ = std::make_shared<rclcpp::Node>(
        node->get_name() + std::string("_ocs2"), node->get_namespace(), transportOptions);
    setupMpc();

    CentroidalModelPinocchioMapping mapping(leggedInterface_->getCentroidalModelInfo());
    eeKinematicsPtr_ = std::make_shared<PinocchioEndEffectorKinematics>(
        leggedInterface_->getPinocchioInterface(), mapping, contactNames_);
    robotVisualizer_ = std::make_shared<ocs2::legged_robot::LeggedRobotVisualizer>(
        leggedInterface_->getPinocchioInterface(), leggedInterface_->getCentroidalModelInfo(),
        *eeKinematicsPtr_, transportNode_);
    selfCollisionVisualization_ = std::make_shared<LeggedSelfCollisionVisualization>(
        leggedInterface_->getPinocchioInterface(), leggedInterface_->getGeometryInterface(),
        mapping, transportNode_);

    setupStateEstimate(taskFile, verbose);
    contactPublisher_ = std::make_shared<realtime_tools::RealtimePublisher<legged_interface::msg::ContactProbabilities>>(
        transportNode_->create_publisher<legged_interface::msg::ContactProbabilities>("/contact_probabilities", rclcpp::SensorDataQoS()));
    contactPublisher_->msg_.leg_names = {"right_front", "left_front", "right_rear", "left_rear"};
    const auto contactSource = node->get_parameter("contact_source").as_string();
    if (contactSource != "gazebo" && contactSource != "shadow" && contactSource != "ncdm") {
      throw std::invalid_argument("contact_source must be gazebo, shadow or ncdm");
    }
    applyEstimatedContacts_ = contactSource == "ncdm";
    pointFootContact_.reset();
    contactDiagnostics_.reset();
    if (contactSource != "gazebo") {
      NormalizedContactParameters parameters;
      parameters.minimumVerticalForce = node->get_parameter("ncdm.minimum_vertical_force").as_double();
      const double leaveForce = node->get_parameter("ncdm.leave_vertical_force").as_double();
      parameters.leaveVerticalForce = leaveForce == 0.0 ? parameters.minimumVerticalForce : leaveForce;
      parameters.frictionMean = node->get_parameter("ncdm.friction_mean").as_double();
      parameters.frictionStdDev = node->get_parameter("ncdm.friction_stddev").as_double();
      parameters.enterProbability = node->get_parameter("ncdm.enter_probability").as_double();
      parameters.leaveProbability = node->get_parameter("ncdm.leave_probability").as_double();
      const auto diagnosticRate = node->get_parameter("ncdm.diagnostics_rate_hz").as_int();
      if (diagnosticRate < 1 || diagnosticRate > 500) {
        throw std::invalid_argument("ncdm.diagnostics_rate_hz must be between 1 and 500");
      }
      contactDiagnosticPeriod_ = 1000000000 / diagnosticRate;
      pointFootContact_ = std::make_unique<PointFootContactEstimator>(
          leggedInterface_->getPinocchioInterface(), contactNames_, imuName_, parameters);
      contactDiagnostics_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
          transportNode_->create_publisher<std_msgs::msg::Float64MultiArray>("ncdm/contact_comparison", 10));
      contactDiagnostics_->msg_.data.resize(1 + 4 * 5 + 4);
    }
    wbc_ = std::make_shared<HierarchicalWbc>(leggedInterface_->getPinocchioInterface(),
                                         leggedInterface_->getCentroidalModelInfo(), *eeKinematicsPtr_);
    wbc_->loadTasksSetting(taskFile, verbose);
    safetyChecker_ = std::make_shared<SafetyChecker>(leggedInterface_->getCentroidalModelInfo());

    transportExecutor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    transportExecutor_->add_node(transportNode_);
    transportThread_ = std::thread([this]() { transportExecutor_->spin(); });
    setupMrt();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Controller configuration failed: %s", error.what());
    stopThreads();
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedController::on_activate(const rclcpp_lifecycle::State&) {
  try {
    faulted_ = false;
    cheaterStartupSanitization_ = useCheaterEstimator();
    cheaterStartupStableCycles_ = 0;
    const size_t expectedCommands = jointNames_.size() * 5;
    const size_t expectedStates = jointNames_.size() * (pointFootContact_ ? 3 : 2) + contactNames_.size() + 37;
    if (command_interfaces_.size() != expectedCommands || state_interfaces_.size() != expectedStates) {
      throw std::runtime_error("ros2_control assigned an unexpected number of hardware interfaces");
    }

    hybridJointHandles_.clear();
    jointPositionHandles_.clear();
    jointVelocityHandles_.clear();
    hybridJointHandles_.reserve(jointNames_.size());
    jointPositionHandles_.reserve(jointNames_.size());
    jointVelocityHandles_.reserve(jointNames_.size());
    for (size_t i = 0; i < jointNames_.size(); ++i) {
      const auto& joint = jointNames_[i];
      hybridJointHandles_.emplace_back(
          interfaceByName(command_interfaces_, joint + "/" + kPositionCommandInterface),
          interfaceByName(command_interfaces_, joint + "/" + kVelocityCommandInterface),
          interfaceByName(command_interfaces_, joint + "/" + kKpCommandInterface),
          interfaceByName(command_interfaces_, joint + "/" + kKdCommandInterface),
          interfaceByName(command_interfaces_, joint + "/" + kEffortCommandInterface));
      jointPositionHandles_.push_back(&interfaceByName(
          state_interfaces_, joint + "/" + hardware_interface::HW_IF_POSITION));
      jointVelocityHandles_.push_back(&interfaceByName(
          state_interfaces_, joint + "/" + hardware_interface::HW_IF_VELOCITY));
    }
    appliedEffortHandles_.clear();
    lastContactDiagnosticStamp_ = 0;
    lastContactPublishStamp_ = 0;
    if (pointFootContact_) {
      pointFootContact_->reset();
      for (const auto& joint : jointNames_) {
        appliedEffortHandles_.push_back(&interfaceByName(state_interfaces_, joint + "/applied_effort"));
      }
    }
    contactHandles_.clear();
    for (const auto& contact : contactNames_) {
      contactHandles_.emplace_back(interfaceByName(
          state_interfaces_, contact + "/" + kContactStateInterface));
    }
    imuHandles_.clear();
    for (const auto& name : imuInterfaceNames(imuName_)) {
      imuHandles_.push_back(&interfaceByName(state_interfaces_, name));
    }

    // A zero/default floating-base pose produces an invalid first MPC policy.
    // During simulation, wait for the odometry generated by the paused warmup
    // steps before constructing the initial observation.
    const auto estimatorDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!stateEstimate_->isReady() && rclcpp::ok() &&
           std::chrono::steady_clock::now() < estimatorDeadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (!stateEstimate_->isReady()) {
      throw std::runtime_error("State estimator did not receive its initial measurement");
    }

    currentObservation_.state.setZero(leggedInterface_->getCentroidalModelInfo().stateDim);
    currentObservation_.input.setZero(leggedInterface_->getCentroidalModelInfo().inputDim);
    currentObservation_.mode = ocs2::legged_robot::ModeNumber::STANCE;
    updateStateEstimation(get_node()->now(), rclcpp::Duration::from_seconds(0.002));

    RCLCPP_INFO_STREAM(get_node()->get_logger(),
                       "Initial measured state: base_z=" << currentObservation_.state(8)
                       << ", joints="
                       << currentObservation_.state.tail(
                              leggedInterface_->getCentroidalModelInfo().actuatedDofNum).transpose());

    const auto& modelInfo = leggedInterface_->getCentroidalModelInfo();
    const vector_t measuredInitialMomentum =
        centroidal_model::getNormalizedMomentum(currentObservation_.state, modelInfo);
    if (measuredInitialMomentum.norm() > 1.0) {
      RCLCPP_WARN_STREAM(get_node()->get_logger(),
                         "Rejecting startup collision impulse from the initial observation: "
                             << measuredInitialMomentum.transpose());
    }
    // Activation occurs while the simulator is paused and the intended initial
    // condition is stationary. Do not seed MPC with the spawn/contact impulse.
    centroidal_model::getNormalizedMomentum(currentObservation_.state, modelInfo).setZero();

    // Match the ROS 1 startup behavior: hold the complete measured state.
    // This avoids a discontinuous base-height command on the first MPC solve.
    // Hold the measured pose, but request a stationary robot.
    vector_t initialTargetState = currentObservation_.state;
    vector_t initialTargetInput = vector_t::Zero(modelInfo.inputDim);
    TargetTrajectories initialTarget({currentObservation_.time}, {initialTargetState}, {initialTargetInput});

    mpcMrtInterface_->setCurrentObservation(currentObservation_);
    mpcMrtInterface_->getReferenceManager().setTargetTrajectories(initialTarget);
    RCLCPP_INFO(get_node()->get_logger(), "Waiting for the initial MPC policy...");
    while (!mpcMrtInterface_->initialPolicyReceived() && controllerRunning_ && rclcpp::ok()) {
      mpcMrtInterface_->advanceMpc();
      std::this_thread::sleep_for(std::chrono::duration<double>(
          1.0 / leggedInterface_->mpcSettings().mrtDesiredFrequency_));
    }
    if (!mpcMrtInterface_->initialPolicyReceived()) {
      throw std::runtime_error("Initial MPC policy was not received");
    }
    mpcRunning_ = true;
    RCLCPP_INFO(get_node()->get_logger(), "Initial MPC policy received");
  } catch (const std::exception& error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Controller activation failed: %s", error.what());
    setSafeCommand();
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type LeggedController::update(const rclcpp::Time& time,
                                                            const rclcpp::Duration& period) {
  if (faulted_) {
    setSafeCommand();
    return controller_interface::return_type::OK;
  }
  if (!controllerRunning_ || !mpcRunning_) {
    faulted_ = true;
    setSafeCommand();
    return controller_interface::return_type::ERROR;
  }

  try {
    updateStateEstimation(time, period);
    mpcMrtInterface_->setCurrentObservation(currentObservation_);
    mpcMrtInterface_->updatePolicy();

    vector_t optimizedState;
    vector_t optimizedInput;
    size_t plannedMode = 0;
    mpcMrtInterface_->evaluatePolicy(currentObservation_.time, currentObservation_.state,
                                     optimizedState, optimizedInput, plannedMode);
    currentObservation_.input = optimizedInput;

    const vector_t wbcSolution = wbc_->update(optimizedState, optimizedInput, measuredRbdState_,
                                              plannedMode, period.seconds());
    const vector_t torque = wbcSolution.tail(leggedInterface_->getCentroidalModelInfo().actuatedDofNum);
    const vector_t positionDesired = centroidal_model::getJointAngles(
        optimizedState, leggedInterface_->getCentroidalModelInfo());
    const vector_t velocityDesired = centroidal_model::getJointVelocities(
        optimizedInput, leggedInterface_->getCentroidalModelInfo());

    if (!safetyChecker_->check(currentObservation_, optimizedState, optimizedInput)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Safety check failed; stopping controller output");
      setSafeCommand();
      mpcRunning_ = false;
      faulted_ = true;
      return controller_interface::return_type::ERROR;
    }

    for (size_t i = 0; i < hybridJointHandles_.size(); ++i) {
      hybridJointHandles_[i].setCommand(JointCommand{positionDesired(i), velocityDesired(i), 0.0, jointKd_, torque(i)});
    }

    robotVisualizer_->update(currentObservation_, mpcMrtInterface_->getPolicy(), mpcMrtInterface_->getCommand());
    selfCollisionVisualization_->update(currentObservation_);
    observationPublisher_->publish(ros_msg_conversions::createObservationMsg(currentObservation_));
  } catch (const std::exception& error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Controller update failed: %s", error.what());
    setSafeCommand();
    mpcRunning_ = false;
    faulted_ = true;
    return controller_interface::return_type::ERROR;
  }
  return controller_interface::return_type::OK;
}

void LeggedController::updateStateEstimation(const rclcpp::Time& time, const rclcpp::Duration& period) {
  vector_t jointPosition(jointNames_.size());
  vector_t jointVelocity(jointNames_.size());
  for (size_t i = 0; i < jointNames_.size(); ++i) {
    jointPosition(i) = jointPositionHandles_[i]->get_value();
    jointVelocity(i) = jointVelocityHandles_[i]->get_value();
  }

  contact_flag_t contacts{};
  for (size_t i = 0; i < contactNames_.size(); ++i) {
    contacts[i] = contactHandles_[i].isContact();
  }

  Eigen::Quaternion<scalar_t> orientation;
  orientation.coeffs() << imuHandles_[0]->get_value(), imuHandles_[1]->get_value(),
      imuHandles_[2]->get_value(), imuHandles_[3]->get_value();
  vector3_t angularVelocity;
  angularVelocity << imuHandles_[4]->get_value(), imuHandles_[5]->get_value(), imuHandles_[6]->get_value();
  vector3_t linearAcceleration;
  linearAcceleration << imuHandles_[7]->get_value(), imuHandles_[8]->get_value(), imuHandles_[9]->get_value();
  matrix3_t orientationCovariance;
  matrix3_t angularVelocityCovariance;
  matrix3_t linearAccelerationCovariance;
  for (size_t i = 0; i < 9; ++i) {
    orientationCovariance(i) = imuHandles_[10 + i]->get_value();
    angularVelocityCovariance(i) = imuHandles_[19 + i]->get_value();
    linearAccelerationCovariance(i) = imuHandles_[28 + i]->get_value();
  }

  stateEstimate_->updateJointStates(jointPosition, jointVelocity);
  if (pointFootContact_) {
    vector_t appliedEffort(jointNames_.size());
    for (std::size_t i = 0; i < appliedEffortHandles_.size(); ++i) {
      appliedEffort(i) = appliedEffortHandles_[i]->get_value();
    }
    const auto stamp = time.nanoseconds();
    const auto estimates = pointFootContact_->update(stamp, jointPosition, jointVelocity, appliedEffort,
                                                     orientation, angularVelocity, linearAcceleration);
    if ((stamp < lastContactDiagnosticStamp_ || stamp - lastContactDiagnosticStamp_ >= contactDiagnosticPeriod_) &&
        contactDiagnostics_->trylock()) {
      auto& output = contactDiagnostics_->msg_.data;
      output[0] = time.seconds();
      for (std::size_t i = 0; i < estimates.size(); ++i) {
        const auto& result = estimates[i];
        const std::size_t field = 1 + 5 * i;
        output[field] = result.force.z();
        output[field + 1] = result.estimate.probability;
        output[field + 2] = result.estimate.valid;
        output[field + 3] = result.estimate.stance;
        output[field + 4] = contacts[i];
        output[21 + i] = std::hypot(result.force.x(), result.force.y());
      }
      contactDiagnostics_->unlockAndPublish();
      lastContactDiagnosticStamp_ = stamp;
    }
    if (applyEstimatedContacts_) {
      for (std::size_t i = 0; i < estimates.size(); ++i) {
        contacts[i] = estimates[i].estimate.valid && estimates[i].estimate.stance;
      }
    }
  }
  const auto canonicalContacts = wql::contactsFromOcs2(contacts);
  const auto contactStamp = time.nanoseconds();
  if ((contactStamp < lastContactPublishStamp_ || contactStamp - lastContactPublishStamp_ >= 20000000) &&
      contactPublisher_->trylock()) {
    auto& msg = contactPublisher_->msg_;
    msg.header.stamp = time;
    for (std::size_t i = 0; i < canonicalContacts.size(); ++i) msg.probability[i] = canonicalContacts[i] ? 1.0 : 0.0;
    contactPublisher_->unlockAndPublish();
    lastContactPublishStamp_ = contactStamp;
  }
  stateEstimate_->updateCanonicalContact(canonicalContacts);
  stateEstimate_->updateImu(orientation, angularVelocity, linearAcceleration, orientationCovariance,
                            angularVelocityCovariance, linearAccelerationCovariance);
  measuredRbdState_ = stateEstimate_->update(time, period);
  currentObservation_.time += period.seconds();
  const scalar_t previousYaw = currentObservation_.state(9);
  currentObservation_.state = rbdConversions_->computeCentroidalStateFromRbdModel(measuredRbdState_);
  currentObservation_.state(9) = previousYaw +
      angles::shortest_angular_distance(previousYaw, currentObservation_.state(9));

  // Gazebo can publish several stale spawn/contact impulses while the world is
  // transitioning from paused warm-up to closed-loop control. Keep both MPC
  // and WBC stationary until five consecutive physically plausible samples
  // have arrived. This path is enabled only for the ground-truth estimator.
  if (cheaterStartupSanitization_) {
    const auto& info = leggedInterface_->getCentroidalModelInfo();
    auto momentum = centroidal_model::getNormalizedMomentum(currentObservation_.state, info);
    constexpr scalar_t kMaximumStartupMomentumNorm = 1.0;
    constexpr size_t kRequiredStableCycles = 5;
    if (momentum.norm() > kMaximumStartupMomentumNorm) {
      momentum.setZero();
      measuredRbdState_.tail(info.generalizedCoordinatesNum).setZero();
      cheaterStartupStableCycles_ = 0;
    } else if (++cheaterStartupStableCycles_ >= kRequiredStableCycles) {
      cheaterStartupSanitization_ = false;
      RCLCPP_INFO(get_node()->get_logger(), "Cheater estimator startup samples are stable");
    }
  }
  currentObservation_.mode = stateEstimate_->getMode();
}

void LeggedController::setupLeggedInterface(const std::string& taskFile, const std::string& urdfFile,
                                            const std::string& referenceFile, bool verbose) {
  leggedInterface_ = std::make_shared<LeggedInterface>(taskFile, urdfFile, referenceFile);
  leggedInterface_->setupOptimalControlProblem(taskFile, urdfFile, referenceFile, verbose);
}

void LeggedController::setupMpc() {
  mpc_ = std::make_shared<SqpMpc>(leggedInterface_->mpcSettings(), leggedInterface_->sqpSettings(),
                                  leggedInterface_->getOptimalControlProblem(), leggedInterface_->getInitializer());
  rbdConversions_ = std::make_shared<CentroidalModelRbdConversions>(
      leggedInterface_->getPinocchioInterface(), leggedInterface_->getCentroidalModelInfo());

  constexpr char robotName[] = "legged_robot";
  auto gaitReceiver = std::make_shared<ocs2::legged_robot::GaitReceiver>(
      transportNode_, leggedInterface_->getSwitchedModelReferenceManagerPtr()->getGaitSchedule(), robotName);
  auto rosReferenceManager = std::make_shared<RosReferenceManager>(
      robotName, leggedInterface_->getReferenceManagerPtr());
  rosReferenceManager->subscribe(transportNode_, rclcpp::QoS(1));
  mpc_->getSolverPtr()->addSynchronizedModule(gaitReceiver);
  mpc_->getSolverPtr()->setReferenceManager(rosReferenceManager);
  observationPublisher_ = transportNode_->create_publisher<ocs2_ros2_msgs::msg::MpcObservation>(
      std::string(robotName) + "/mpc_observation", rclcpp::QoS(1));
}

void LeggedController::setupMrt() {
  mpcMrtInterface_ = std::make_shared<MPC_MRT_Interface>(*mpc_);
  mpcMrtInterface_->initRollout(&leggedInterface_->getRollout());
  controllerRunning_ = true;
  mpcRunning_ = false;
  faulted_ = false;
  mpcThread_ = std::thread([this]() {
    while (controllerRunning_) {
      try {
        executeAndSleep([this]() {
          if (mpcRunning_) {
            mpcMrtInterface_->advanceMpc();
          }
        }, leggedInterface_->mpcSettings().mpcDesiredFrequency_);
      } catch (const std::exception& error) {
        RCLCPP_ERROR(get_node()->get_logger(), "MPC thread failed: %s", error.what());
        mpcRunning_ = false;
        controllerRunning_ = false;
      }
    }
  });
  setThreadPriority(leggedInterface_->sqpSettings().threadPriority, mpcThread_);
}

void LeggedController::setupStateEstimate(const std::string& taskFile, bool verbose) {
  if (useCheaterEstimator()) {
    stateEstimate_ = std::make_shared<FromTopicStateEstimate>(
        get_node(), leggedInterface_->getPinocchioInterface(), leggedInterface_->getCentroidalModelInfo(),
        *eeKinematicsPtr_);
  } else {
    auto estimator = std::make_shared<KalmanFilterEstimate>(
        get_node(), leggedInterface_->getPinocchioInterface(), leggedInterface_->getCentroidalModelInfo(),
        *eeKinematicsPtr_);
    estimator->loadSettings(taskFile, verbose);
    stateEstimate_ = std::move(estimator);
  }
  currentObservation_.time = 0.0;
}

void LeggedController::setSafeCommand() {
  if (hybridJointHandles_.size() != jointNames_.size() || jointPositionHandles_.size() != jointNames_.size()) {
    return;
  }
  for (size_t i = 0; i < hybridJointHandles_.size(); ++i) {
    hybridJointHandles_[i].setCommand(JointCommand{jointPositionHandles_[i]->get_value(), 0.0, 0.0, jointKd_, 0.0});
  }
}

void LeggedController::stopThreads() {
  mpcRunning_ = false;
  controllerRunning_ = false;
  if (transportExecutor_) {
    transportExecutor_->cancel();
  }
  if (mpcThread_.joinable()) {
    mpcThread_.join();
  }
  if (transportThread_.joinable()) {
    transportThread_.join();
  }
  if (transportExecutor_ && transportNode_) {
    transportExecutor_->remove_node(transportNode_);
  }
  transportExecutor_.reset();
}

controller_interface::CallbackReturn LeggedController::on_deactivate(const rclcpp_lifecycle::State&) {
  mpcRunning_ = false;
  setSafeCommand();
  hybridJointHandles_.clear();
  contactHandles_.clear();
  jointPositionHandles_.clear();
  jointVelocityHandles_.clear();
  imuHandles_.clear();
  appliedEffortHandles_.clear();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedController::on_cleanup(const rclcpp_lifecycle::State&) {
  stopThreads();
  robotVisualizer_.reset();
  selfCollisionVisualization_.reset();
  observationPublisher_.reset();
  contactDiagnostics_.reset();
  contactPublisher_.reset();
  pointFootContact_.reset();
  stateEstimate_.reset();
  wbc_.reset();
  safetyChecker_.reset();
  mpcMrtInterface_.reset();
  mpc_.reset();
  leggedInterface_.reset();
  transportNode_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedController::on_error(const rclcpp_lifecycle::State&) {
  setSafeCommand();
  stopThreads();
  return controller_interface::CallbackReturn::SUCCESS;
}

}  // namespace legged

PLUGINLIB_EXPORT_CLASS(legged::LeggedController, controller_interface::ControllerInterface)
PLUGINLIB_EXPORT_CLASS(legged::LeggedCheaterController, controller_interface::ControllerInterface)
