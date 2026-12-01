#pragma once

#include "legged_wbc/WholeBodyController.hpp"

namespace wql {

[[nodiscard]] std::array<TrackingTask, 2> buildWholeBodyTrackingCosts(
    const RobotModelData& model, const WbcReference& reference, const WbcParameters& parameters,
    const std::array<WbcWheelGeometry, kLegCount>& wheels,
    const std::array<Eigen::Index, kLegCount>& columns, Eigen::Index support_count);

}  // namespace wql
