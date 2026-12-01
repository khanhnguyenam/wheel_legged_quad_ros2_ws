#pragma once

#include "legged_common/Types.hpp"
#include "legged_common/Validation.hpp"

#include <array>

namespace wql {

    // All translational quantities and Jacobian rows are expressed in W.
    // Jacobian columns follow u = [v_WB, omega_B, dq_joint].
    struct PointKinematics {
        Pose pose_W{};
        MatrixX J_W{};
        Vector3 Jdot_u_W{Vector3::Zero()};
    };

    struct AngularKinematics {
        Quaternion orientation_W{Quaternion::Identity()};
        MatrixX J_omega_W{};
        Vector3 Jdot_u_omega_W{Vector3::Zero()};
    };

    struct RobotModelData {
        // Set by RobotModel::evaluate after compute(); contact assembly must
        // use the same configuration and velocity as this evaluation.
        GeneralizedState evaluated_state{};
        WheelModelParameters wheel_parameters{};
        MatrixX M{};
        VectorX h{};

        Pose base_pose_WB{};
        Vector3 com_position_W{Vector3::Zero()};
        Vector3 com_velocity_W{Vector3::Zero()};
        MatrixX J_com_W{};
        Vector3 Jdot_u_com_W{Vector3::Zero()};

        // Actual axle centers, including the lateral SE25 wheel offset b.
        std::array<PointKinematics, kLegCount> wheel_center{};
        // Ideal-disk contact points require terrain and are assembled later.
        std::array<AngularKinematics, kLegCount> leg_fixed_frame{};
        std::array<AngularKinematics, kLegCount> wheel_fixed_frame{};
        std::array<Vector3, kLegCount> wheel_axis_y_W{};

        MatrixX S_actuated{};
        MatrixX S_floating_base{};
    };

    [[nodiscard]] ValidationResult validate(const RobotModelData& data,
                                            Eigen::Index joint_count,
                                            const NumericalTolerances& tolerances);


} // namespace wql
