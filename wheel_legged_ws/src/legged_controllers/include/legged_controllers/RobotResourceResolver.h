// Resolves robot-independent OCS2 configuration and URDF resource paths.

#pragma once

#include <filesystem>
#include <stdexcept>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace legged {

struct RobotResourceFiles {
  std::string task;
  std::string reference;
  std::string urdf;
};

inline void requireRegularFile(const std::filesystem::path& path,
                               const std::string& resourceName) {
  if (!std::filesystem::is_regular_file(path)) {
    throw std::invalid_argument(
        resourceName + " file does not exist: " + path.string());
  }
}

inline RobotResourceFiles resolveRobotResourceFiles(
    const std::string& robotType,
    const std::string& descriptionPackage,
    const std::string& urdfRelativePath,
    const std::string& taskFileOverride,
    const std::string& referenceFileOverride,
    const std::string& urdfFileOverride) {
  if (robotType.empty()) {
    throw std::invalid_argument("robot_type must not be empty");
  }

  const std::filesystem::path controllerShare =
      ament_index_cpp::get_package_share_directory(
          "legged_controllers");

  const std::filesystem::path taskFile =
      taskFileOverride.empty()
          ? controllerShare / "config" / robotType / "task.info"
          : std::filesystem::path(taskFileOverride);

  const std::filesystem::path referenceFile =
      referenceFileOverride.empty()
          ? controllerShare / "config" / robotType / "reference.info"
          : std::filesystem::path(referenceFileOverride);

  std::filesystem::path urdfFile;

  if (!urdfFileOverride.empty()) {
    urdfFile = urdfFileOverride;
  } else {
    if (descriptionPackage.empty()) {
      throw std::invalid_argument(
          "description_package must not be empty when urdf_file is not provided");
    }

    const std::filesystem::path descriptionShare =
        ament_index_cpp::get_package_share_directory(
            descriptionPackage);

    const std::filesystem::path relativePath =
        urdfRelativePath.empty()
            ? std::filesystem::path("urdf") /
                  (robotType + ".urdf")
            : std::filesystem::path(urdfRelativePath);

    urdfFile = descriptionShare / relativePath;
  }

  requireRegularFile(taskFile, "Task");
  requireRegularFile(referenceFile, "Reference");
  requireRegularFile(urdfFile, "URDF");

  return {
      taskFile.lexically_normal().string(),
      referenceFile.lexically_normal().string(),
      urdfFile.lexically_normal().string(),
  };
}

}  // namespace legged