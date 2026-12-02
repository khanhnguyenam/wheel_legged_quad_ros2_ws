#pragma once

#include "legged_interface/JointLimits.hpp"
#include "legged_interface/RobotModel.hpp"

#include <pinocchio/multibody/model.hpp>

#include <array>
#include <string>

namespace wql {
    
// Joint order is FR, FL, RR, RL with hip, thigh, calf and wheel per leg.
struct WheelLeggedModelNames {
    std::array<std::string, 16> joints{
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint", "FR_foot_joint",
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "FL_foot_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint", "RR_foot_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint", "RL_foot_joint"};
    std::array<std::string, 4> wheel_frames{"FR_foot", "FL_foot", "RR_foot", "RL_foot"};
};

class PinocchioRobotModel final : public RobotModel {
    private:
        static constexpr std::size_t kJointCount = 16;

        pinocchio::Model model_;
        WheelModelParameters wheel_parameters_;
        WheelLeggedModelNames names_;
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
            NumericalTolerances tolerances = {},
            const WheelLeggedModelNames& names = {}
        );  
};

} // namespace wql
