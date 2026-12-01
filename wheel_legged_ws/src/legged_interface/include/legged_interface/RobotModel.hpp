#pragma once

#include "legged_interface/RobotModelData.hpp"

namespace wql {

    struct RobotModelEvaluation {
        ValidationResult status{};
        RobotModelData data{};

        [[nodiscard]] explicit operator bool() const noexcept {
            return static_cast<bool> (status);
        }
    };

    class RobotModel {
        public:
            explicit RobotModel(Eigen::Index joint_count,
                                NumericalTolerances tolerances = {});

            virtual ~RobotModel();

            [[nodiscard]] Eigen::Index jointCount() const noexcept;
            [[nodiscard]] Eigen::Index velocityDimension() const noexcept;
            [[nodiscard]] RobotModelEvaluation evaluate(const GeneralizedState& state) const;

        protected:
            [[nodiscard]] virtual RobotModelData compute(const GeneralizedState& state) const = 0;

        private:
            Eigen::Index joint_count_{};
            NumericalTolerances tolerances_{};
    };

} // namespace wql