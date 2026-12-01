#include "legged_wbc/constraint/WholeBodyConstraints.hpp"
#include "legged_wbc/constraint/JointMotionConstraint.hpp"

#include "legged_interface/constraint/FrictionCone.hpp"
#include <utility>

namespace wql {

WholeBodyConstraints buildWholeBodyConstraints(
    const RobotModelData& model, const WbcParameters& parameters,
    const std::array<WbcWheelGeometry, kLegCount>& wheels,
    const std::array<Eigen::Index, kLegCount>& columns, Eigen::Index nc, const WbcReference& reference)
{
    const auto nu = model.M.rows();
    const auto nj = parameters.torque_limits_nm.size();
    const auto n = nu + 3 * nc;
    // The wrench variables are world-frame forces on the planned supports.
    MatrixX inverse_dynamics = MatrixX::Zero(nu, n);
    inverse_dynamics.leftCols(nu) = model.M;
    for (std::size_t i = 0; i < kLegCount; ++i) {
        if (columns[i] >= 0) {
            inverse_dynamics.middleCols<3>(nu + 3 * columns[i]) = -wheels[i].C.J_W.transpose();
        }
    }

    QPProblem hard(n);
    const Eigen::Index rolling_rows = reference.allow_lateral_slip ? 2 : 3;
    hard.Aeq = MatrixX::Zero(6 + rolling_rows * nc, n);
    hard.beq.resize(6 + rolling_rows * nc);
    hard.Aeq.topRows<6>() = model.S_floating_base * inverse_dynamics;
    hard.beq.head<6>() = -model.S_floating_base * model.h;
    MatrixX torque_map = model.S_actuated * inverse_dynamics;
    VectorX bias = model.S_actuated * model.h;
    hard.Aineq = MatrixX::Zero(2 * nj + 5 * nc, n);
    hard.bineq = VectorX::Zero(2 * nj + 5 * nc);
    hard.Aineq.topRows(nj) = torque_map;
    hard.Aineq.middleRows(nj, nj) = -torque_map;
    hard.bineq.head(nj) = parameters.torque_limits_nm - bias;
    hard.bineq.segment(nj, nj) = parameters.torque_limits_nm + bias;

    for (std::size_t i = 0; i < kLegCount; ++i) {
        const auto contact = columns[i];
        if (contact >= 0) {
            const auto& wheel = wheels[i];
            const auto row = 6 + rolling_rows * contact;
            const Vector3 bias_acceleration = wheel.rolling_acceleration_W - wheel.C.Jdot_u_W;
            if (reference.allow_lateral_slip) {
                // A fixed-axis wheel can yaw only if the tread slides sideways.
                // Preserve the normal and longitudinal constraints. The moving
                // longitudinal basis also differentiates its projection of slip.
                const Vector3 longitudinal = wheel.frame.R_WC.col(0);
                const Vector3 normal = wheel.frame.R_WC.col(2);
                const Vector3 contact_velocity = wheel.C.J_W * model.evaluated_state.velocity();
                hard.Aeq.block(row, 0, 1, nu) = longitudinal.transpose() * wheel.C.J_W;
                hard.Aeq.block(row + 1, 0, 1, nu) = normal.transpose() * wheel.C.J_W;
                hard.beq(row) = longitudinal.dot(bias_acceleration)
                    - wheel.longitudinal_direction_rate_W.dot(contact_velocity);
                hard.beq(row + 1) = normal.dot(bias_acceleration);
            } else {
                hard.Aeq.block(row, 0, 3, nu) = wheel.C.J_W;
                hard.beq.segment<3>(row) = bias_acceleration;
            }
            const auto cone = buildFrictionCone(wheel.frame.R_WC, parameters.friction,
                                                reference.minimum_normal_force_n);
            hard.Aineq.block<5, 3>(2 * nj + 5 * contact, nu + 3 * contact) = cone.jacobian_W;
            hard.bineq.segment<5>(2 * nj + 5 * contact) = cone.upper_bound;
        }
    }
    if (!parameters.joint_limits.empty()) {
        MatrixX joint_acceleration = MatrixX::Zero(nj, n);
        joint_acceleration.leftCols(nu) = model.S_actuated;
        constrainJointMotion(hard, joint_acceleration, model.evaluated_state.q_joint,
            model.evaluated_state.dq_joint, parameters.joint_limits, parameters.joint_preview_s);
    }
    return {std::move(hard), std::move(inverse_dynamics), std::move(torque_map), std::move(bias)};
}
}  // namespace wql
