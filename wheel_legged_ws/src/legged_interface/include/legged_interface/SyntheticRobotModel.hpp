
#pragma once

#include "legged_interface/RobotModel.hpp"

namespace wql {

// Deterministic, analytically differentiable fixture. Its numbers are examples,
// not identified parameters of a real robot.
class SyntheticRobotModel final : public RobotModel {
public:
    static constexpr Eigen::Index kJointsPerLeg{4};
    static constexpr Eigen::Index kJointCount{16};

    [[nodiscard]] static WheelModelParameters exampleParameters();

    explicit SyntheticRobotModel(
        NumericalTolerances tolerances = {},
        WheelModelParameters parameters = exampleParameters());

    [[nodiscard]] const WheelModelParameters& parameters() const noexcept;

protected:
    [[nodiscard]] RobotModelData compute(
        const GeneralizedState& state) const override;

private:
    WheelModelParameters parameters_;
};

}  // namespace wql
