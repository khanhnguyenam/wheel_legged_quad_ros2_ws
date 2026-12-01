#include "legged_interface/SyntheticRobotModel.hpp"
#include "legged_common/MathUtils.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace wql {
namespace {

// SE25 Eq. (11): F includes the lateral side*b offset from the calf end;
// E = F + R_hip*[0, 0, -d] - r_f*e_z(B).
void fillWheelKinematics(const GeneralizedState& state, const Matrix3& R_WB,
                         const WheelModelParameters& parameters,
                         std::size_t leg, RobotModelData& data)
{
    constexpr Eigen::Index n_u = 6 + SyntheticRobotModel::kJointCount;
    const Eigen::Index j = static_cast<Eigen::Index>(leg)
        * SyntheticRobotModel::kJointsPerLeg;
    const double q0 = state.q_joint(j);
    const double q1 = state.q_joint(j + 1);
    const double q2 = state.q_joint(j + 2);
    const double spin = state.q_joint(j + 3);
    const double dq0 = state.dq_joint(j);
    const double dq1 = state.dq_joint(j + 1);
    const double dq2 = state.dq_joint(j + 2);
    const double dspin = state.dq_joint(j + 3);
    const double q23 = q1 + q2;
    const double dq23 = dq1 + dq2;
    const auto& g = parameters.geometry;
    const double A = g.l2_m * std::cos(q1) + g.l3_m * std::cos(q23);
    const double B = g.l2_m * std::sin(q1) + g.l3_m * std::sin(q23);
    const Matrix3 R_hip =
        Eigen::AngleAxisd(q0, Vector3::UnitX()).toRotationMatrix();
    // SE25 Eq. (11): b shifts the actual axle center laterally from the
    // calf end. The endpoint model applies only d and r_f after this point.
    const double side = leg == 0 || leg == 2 ? 1.0 : -1.0;
    const Vector3 v{B, g.l1_m + side * g.b_m, A};
    const Vector3 v_q1{A, 0.0, -B};
    const Vector3 v_q2{g.l3_m * std::cos(q23), 0.0,
                       -g.l3_m * std::sin(q23)};
    const Vector3 v_dot = v_q1 * dq1 + v_q2 * dq2;
    const Vector3 v_ddot{
        -g.l2_m * std::sin(q1) * dq1 * dq1
            - g.l3_m * std::sin(q23) * dq23 * dq23,
        0.0,
        -g.l2_m * std::cos(q1) * dq1 * dq1
            - g.l3_m * std::cos(q23) * dq23 * dq23};
    const Vector3 ex = Vector3::UnitX();
    const Vector3 rho_B = parameters.hip_B[leg] + R_hip * v;
    const Vector3 rho_dot_B = R_hip * (ex.cross(v) * dq0 + v_dot);
    const Vector3 rho_ddot_B = R_hip * (
        ex.cross(ex.cross(v)) * (dq0 * dq0)
        + 2.0 * ex.cross(v_dot) * dq0 + v_ddot);
    const Quaternion q_BF0{
        Eigen::AngleAxisd(q0, ex)
        * Eigen::AngleAxisd(q23, Vector3::UnitY())};
    const Quaternion q_BF = q_BF0 * Quaternion{
        Eigen::AngleAxisd(spin, Vector3::UnitY())};
    const Vector3 axle_B = R_hip * Vector3::UnitY();

    PointKinematics& center = data.wheel_center[leg];
    center.pose_W = {state.p_WB + R_WB * rho_B, state.q_WB * q_BF0};
    center.J_W = MatrixX::Zero(3, n_u);
    center.J_W.block<3, 3>(0, 0).setIdentity();
    center.J_W.block<3, 3>(0, 3) = -R_WB * skew(rho_B);
    center.J_W.col(6 + j) = R_WB * R_hip * ex.cross(v);
    center.J_W.col(7 + j) = R_WB * R_hip * v_q1;
    center.J_W.col(8 + j) = R_WB * R_hip * v_q2;
    center.Jdot_u_W = R_WB * (
        state.omega_B.cross(state.omega_B.cross(rho_B))
        + 2.0 * state.omega_B.cross(rho_dot_B) + rho_ddot_B);

    const auto fillAngular = [&](AngularKinematics& angular,
                                 const Quaternion& orientation,
                                 double pitch_rate, bool spins) {
        angular.orientation_W = state.q_WB * orientation;
        angular.J_omega_W = MatrixX::Zero(3, n_u);
        angular.J_omega_W.block<3, 3>(0, 3) = R_WB;
        angular.J_omega_W.col(6 + j) = R_WB * ex;
        angular.J_omega_W.col(7 + j) = R_WB * axle_B;
        angular.J_omega_W.col(8 + j) = R_WB * axle_B;
        if (spins) {
            angular.J_omega_W.col(9 + j) = R_WB * axle_B;
        }
        const Vector3 omega_relative_B = ex * dq0 + axle_B * pitch_rate;
        angular.Jdot_u_omega_W = R_WB * (
            state.omega_B.cross(omega_relative_B)
            + ex.cross(axle_B) * (dq0 * pitch_rate));
    };
    fillAngular(data.leg_fixed_frame[leg], q_BF0, dq23, false);
    fillAngular(data.wheel_fixed_frame[leg], q_BF, dq23 + dspin, true);
    data.wheel_axis_y_W[leg] = R_WB * axle_B;
}

}  // namespace

WheelModelParameters SyntheticRobotModel::exampleParameters()
{
    WheelModelParameters parameters;
    parameters.geometry = {0.10, 0.30, 0.25, 0.04, 0.02, 0.08};
    parameters.hip_B = {
        Vector3{ 0.35, -0.20, 0.0},
        Vector3{ 0.35,  0.20, 0.0},
        Vector3{-0.35, -0.20, 0.0},
        Vector3{-0.35,  0.20, 0.0}};
    return parameters;
}

SyntheticRobotModel::SyntheticRobotModel(
    NumericalTolerances tolerances, WheelModelParameters parameters)
    : RobotModel(kJointCount, tolerances), parameters_(parameters)
{
    if (!parameters_.isValid()) {
        throw std::invalid_argument("Invalid synthetic wheel geometry.");
    }
}

const WheelModelParameters& SyntheticRobotModel::parameters() const noexcept
{
    return parameters_;
}

RobotModelData SyntheticRobotModel::compute(const GeneralizedState& state) const
{
    constexpr Eigen::Index n_u = 6 + kJointCount;
    const Matrix3 R_WB = state.q_WB.toRotationMatrix();
    RobotModelData data{};
    data.wheel_parameters = parameters_;
    VectorX inertia = VectorX::Constant(n_u, 1.0);
    inertia.segment<6>(0) << 30.0, 30.0, 32.0, 4.0, 4.5, 5.0;
    for (Eigen::Index j = 0; j < kJointCount; ++j) {
        inertia(6 + j) = 0.6 + 0.03 * static_cast<double>(j);
    }
    VectorX coupling = VectorX::Zero(n_u);
    coupling(0) = 1.0;
    coupling(3) = 0.5;
    for (Eigen::Index j = 0; j < kJointCount; ++j) {
        coupling(6 + j) = 0.01 * static_cast<double>(j + 1);
    }
    data.M = inertia.asDiagonal();
    data.M.noalias() += 0.01 * coupling * coupling.transpose();

    // Dynamics remain an explicitly synthetic SPD fixture, not robot ID.
    data.h = VectorX::Zero(n_u);
    data.h(2) = 32.0 * 9.81;
    data.h.segment<3>(3) = 0.05 * state.omega_B;
    data.h.tail(kJointCount) =
        0.02 * state.q_joint + 0.01 * state.dq_joint;
    data.base_pose_WB = {state.p_WB, state.q_WB};
    const Vector3 rho_com_B{0.02, 0.0, 0.06};
    data.com_position_W = state.p_WB + R_WB * rho_com_B;
    data.J_com_W = MatrixX::Zero(3, n_u);
    data.J_com_W.block<3, 3>(0, 0).setIdentity();
    data.J_com_W.block<3, 3>(0, 3) = -R_WB * skew(rho_com_B);
    data.com_velocity_W = data.J_com_W * state.velocity();
    data.Jdot_u_com_W = R_WB * state.omega_B.cross(
        state.omega_B.cross(rho_com_B));

    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        fillWheelKinematics(state, R_WB, parameters_, leg, data);
    }
    data.S_actuated = MatrixX::Zero(kJointCount, n_u);
    data.S_actuated.block(0, 6, kJointCount, kJointCount).setIdentity();
    data.S_floating_base = MatrixX::Zero(6, n_u);
    data.S_floating_base.block<6, 6>(0, 0).setIdentity();
    return data;
}

}  // namespace wql
