#pragma once

#include "legged_interface/JointLimits.hpp"
#include "legged_interface/RobotModel.hpp"

#include <pinocchio/multibody/model.hpp>

#include <array>
#include <string>

namespace wql {
    
class PinocchioRobotModel final : public RobotModel {
    private:
        static constexpr std::size_t kJointCount = 16;

        pinocchio::Model model_;
        WheelModelParameters wheel_parameters_;
        std::array<pinocchio::JointIndex, kJointCount> joints_{};
        std::array<JointLimits, kJointCount> limits_{};
        std::array<pinocchio::FrameIndex, kLegCount> wheel_frames_{};
        std::array<pinocchio::FrameIndex, kLegCount> leg_fixed_frames_{};

    protected:
        [[nodiscard]] RobotModelData compute (
            const GeneralizedState& state) const override;

    public:
        [[nodiscard]] const auto& jointLimits() const noexcept { return limits_; }

        explicit PinocchioRobotModel (
            const std::string& urdf_path,
            WheelModelParameters wheel_parameters,
            NumericalTolerances tolerances = {}
        );  
};

} // namespace wql
