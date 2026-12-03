// Runs state estimation, in-process OCS2 MPC, WBC, and hybrid joint commands under ros2_control.

#pragma once

#include <pinocchio/fwd.hpp>

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_legged_robot_ros/ocs2_legged_robot_ros/visualization/LeggedRobotVisualizer.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_ros2_msgs/msg/mpc_observation.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <legged_common/hardware_interface/ContactSensorInterface.h>
#include <legged_common/hardware_interface/HybridJointInterface.h>
#include <legged_estimation/StateEstimateBase.h>
#include <legged_estimation/PointFootContactEstimator.h>
#include <legged_interface/LeggedInterface.h>
#include <legged_interface/msg/contact_probabilities.hpp>
#include <legged_wbc/WbcBase.h>

#include "legged_controllers/SafetyChecker.h"
#include "legged_controllers/visualization/LeggedSelfCollisionVisualization.h"

namespace legged {
using namespace ocs2;

class LeggedController : public controller_interface::ControllerInterface {
 public:
  LeggedController() = default;
  ~LeggedController() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previousState) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previousState) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previousState) override;
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previousState) override;
  controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& previousState) override;

 protected:
  virtual bool useCheaterEstimator() const { return false; }
  void updateStateEstimation(const rclcpp::Time& time, const rclcpp::Duration& period);
  void setupLeggedInterface(const std::string& taskFile, const std::string& urdfFile,
                            const std::string& referenceFile, bool verbose);
  void setupMpc();
  void setupMrt();
  void setupStateEstimate(const std::string& taskFile, bool verbose);
  void stopThreads();
  void setSafeCommand();

  std::shared_ptr<LeggedInterface> leggedInterface_;
  std::shared_ptr<PinocchioEndEffectorKinematics> eeKinematicsPtr_;
  std::vector<HybridJointHandle> hybridJointHandles_;
  std::vector<ContactSensorHandle> contactHandles_;
  std::vector<const hardware_interface::LoanedStateInterface*> jointPositionHandles_;
  std::vector<const hardware_interface::LoanedStateInterface*> jointVelocityHandles_;
  std::vector<const hardware_interface::LoanedStateInterface*> imuHandles_;

  SystemObservation currentObservation_;
  vector_t measuredRbdState_;
  std::shared_ptr<StateEstimateBase> stateEstimate_;
  std::shared_ptr<CentroidalModelRbdConversions> rbdConversions_;

  std::shared_ptr<WbcBase> wbc_;
  std::shared_ptr<SafetyChecker> safetyChecker_;
  std::shared_ptr<MPC_BASE> mpc_;
  std::shared_ptr<MPC_MRT_Interface> mpcMrtInterface_;

  std::shared_ptr<ocs2::legged_robot::LeggedRobotVisualizer> robotVisualizer_;
  std::shared_ptr<LeggedSelfCollisionVisualization> selfCollisionVisualization_;
  rclcpp::Publisher<ocs2_ros2_msgs::msg::MpcObservation>::SharedPtr observationPublisher_;

  std::vector<std::string> jointNames_;
  std::vector<std::string> contactNames_;
  std::string imuName_;
  double jointKd_{3.0};

 private:
  std::unique_ptr<PointFootContactEstimator> pointFootContact_;
  std::shared_ptr<realtime_tools::RealtimePublisher<legged_interface::msg::ContactProbabilities>> contactPublisher_;
  std::int64_t lastContactPublishStamp_{0};
  std::vector<const hardware_interface::LoanedStateInterface*> appliedEffortHandles_;
  bool applyEstimatedContacts_ = false;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>> contactDiagnostics_;
  std::int64_t lastContactDiagnosticStamp_ = 0;
  std::int64_t contactDiagnosticPeriod_ = 20000000;
  rclcpp::Node::SharedPtr transportNode_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> transportExecutor_;
  std::thread transportThread_;
  std::thread mpcThread_;
  std::atomic_bool controllerRunning_{false};
  std::atomic_bool mpcRunning_{false};
  std::atomic_bool faulted_{false};
  bool cheaterStartupSanitization_{false};
  size_t cheaterStartupStableCycles_{0};
};

class LeggedCheaterController final : public LeggedController {
 protected:
  bool useCheaterEstimator() const override { return true; }
};

}  // namespace legged
