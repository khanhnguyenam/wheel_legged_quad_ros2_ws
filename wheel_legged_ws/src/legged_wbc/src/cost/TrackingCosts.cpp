#include "legged_wbc/cost/TrackingCosts.hpp"

#include <utility>

namespace wql {

std::array<TrackingTask, 2> buildWholeBodyTrackingCosts(
    const RobotModelData& model, const WbcReference& ref, const WbcParameters& parameters,
    const std::array<WbcWheelGeometry, kLegCount>& wheels,
    const std::array<Eigen::Index, kLegCount>& columns, Eigen::Index nc)
{
    const auto nu = model.M.rows();
    const auto nj = parameters.torque_limits_nm.size();
    const auto n = nu + 3 * nc;
    const Eigen::Index support_rows = ref.allow_lateral_slip ? 2 : 1;
    TrackingTask tracking{MatrixX::Zero(6 + support_rows * nc + 4 * (kLegCount - nc)
        + ref.joint_posture_acceleration.size(), n), {}};
    tracking.b = VectorX::Zero(tracking.A.rows());
    tracking.A.topLeftCorner(3, nu) = ref.com_tracking_weight * model.J_com_W;
    tracking.b.head<3>() = ref.com_tracking_weight * (ref.com_acceleration_W - model.Jdot_u_com_W);
    tracking.A.block<3, 3>(3, 3).setIdentity();
    tracking.b.segment<3>(3) = ref.base_angular_acceleration_B;

    Eigen::Index row = 6;
    for (std::size_t i = 0; i < kLegCount; ++i) {
        const auto& wheel = wheels[i];
        const auto contact = columns[i];
        const Vector3 target = ref.wheel_acceleration_W[i] - wheel.C0.Jdot_u_W;
        if (contact >= 0) {
            const Vector3 x = wheel.frame.R_WC.col(0);
            tracking.A.block(row, 0, 1, nu) = ref.rolling_tracking_weight * x.transpose() * wheel.C0.J_W;
            tracking.b(row++) = ref.rolling_tracking_weight * x.dot(target);
            if (ref.allow_lateral_slip) {
                const Vector3 y = wheel.frame.R_WC.col(1);
                constexpr double lateral_weight = .65;
                tracking.A.block(row, 0, 1, nu) = lateral_weight * y.transpose() * wheel.C0.J_W;
                tracking.b(row++) = lateral_weight * y.dot(target);
            }
        } else {
            tracking.A.block(row, 0, 3, nu) = wheel.C0.J_W;
            tracking.b.segment<3>(row) = target;
            row += 3;
            tracking.A(row, 6 + 4 * i + 3) = 1.0;
            tracking.b(row++) = ref.swing_spin_acceleration[i];
        }
    }
    if (ref.joint_posture_acceleration.size()) {
        tracking.A.block(row, 0, nj, nu) = parameters.posture_weight * model.S_actuated;
        tracking.b.segment(row, nj) = parameters.posture_weight * ref.joint_posture_acceleration;
        if (ref.joint_posture_weight_scale.size()) {
            tracking.A.block(row, 0, nj, nu).array().colwise() *= ref.joint_posture_weight_scale.array();
            tracking.b.segment(row, nj).array() *= ref.joint_posture_weight_scale.array();
        }
    }
    TrackingTask force{MatrixX::Zero(3 * nc, n), VectorX::Zero(3 * nc)};
    force.A.rightCols(3 * nc).setIdentity();

    return {std::move(tracking), std::move(force)};
}
}  // namespace wql
