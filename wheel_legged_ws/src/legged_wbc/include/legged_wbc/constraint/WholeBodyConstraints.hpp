#pragma once

#include "legged_wbc/WholeBodyController.hpp"

namespace wql {

struct WholeBodyConstraints {
    QPProblem problem;
    MatrixX inverse_dynamics;
    MatrixX torque_map;
    VectorX torque_bias;
};

[[nodiscard]] WholeBodyConstraints buildWholeBodyConstraints(
    const RobotModelData& model, const WbcParameters& parameters,
    const std::array<WbcWheelGeometry, kLegCount>& wheels,
    const std::array<Eigen::Index, kLegCount>& columns, Eigen::Index support_count,
    const WbcReference& reference);

}  // namespace wql
