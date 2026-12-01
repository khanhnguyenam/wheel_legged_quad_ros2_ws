// Builds the OCS2 model and runs one stationary SQP-MPC iteration.

#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_legged_robot/gait/LegLogic.h>
#include <ocs2_sqp/SqpMpc.h>

#include "legged_interface/LeggedInterface.h"

int main(int argc, char** argv) {
  try {
    const std::string profile = argc > 1 ? argv[1] : "a1";
    const std::string descriptionPackage = argc > 2 ? argv[2] : "legged_unitree_description"; 
    const std::string urdfRelativePath = argc > 3 ? argv[3] : "urdf/" + profile + ".urdf";
    const std::string controllerShare = ament_index_cpp::get_package_share_directory("legged_controllers");
    const std::string descriptionShare = ament_index_cpp::get_package_share_directory(descriptionPackage);    
    const std::string taskFile = controllerShare + "/config/" + profile + "/task.info";
    const std::string referenceFile = controllerShare + "/config/" + profile + "/reference.info";
    const std::string urdfFile = descriptionShare + "/" + urdfRelativePath;

    legged::LeggedInterface robot(taskFile, urdfFile, referenceFile);
    robot.setupOptimalControlProblem(taskFile, urdfFile, referenceFile, false);
    const auto& info = robot.getCentroidalModelInfo();
    const auto& initialState = robot.getInitialState();

    if (info.stateDim != 24 || info.inputDim != 24 || info.actuatedDofNum != 12 || info.numThreeDofContacts != 4) {
      throw std::runtime_error("Unexpected quadruped dimensions in the generated OCS2 model.");
    }
    if (initialState.size() != static_cast<Eigen::Index>(info.stateDim) || !initialState.allFinite()) {
      throw std::runtime_error("Initial state has the wrong size or contains a non-finite value.");
    }

    const ocs2::vector_t zeroInput = ocs2::vector_t::Zero(info.inputDim);
    robot.getReferenceManagerPtr()->setTargetTrajectories(
        ocs2::TargetTrajectories({0.0}, {initialState}, {zeroInput}));

    ocs2::SqpMpc mpc(robot.mpcSettings(), robot.sqpSettings(), robot.getOptimalControlProblem(), robot.getInitializer());
    mpc.getSolverPtr()->setReferenceManager(robot.getReferenceManagerPtr());
    if (!mpc.run(0.0, initialState, ocs2::legged_robot::ModeNumber::STANCE)) {
      throw std::runtime_error("SQP-MPC did not produce a policy.");
    }

    std::cout << "PASS profile=" << profile << " state_dim=" << info.stateDim << " input_dim=" << info.inputDim
              << " contacts=" << info.numThreeDofContacts << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
