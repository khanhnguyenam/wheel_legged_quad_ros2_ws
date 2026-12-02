#include "legged_interface/PinocchioRobotModel.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/joint/joint-free-flyer.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>

namespace wql {
namespace {

constexpr Eigen::Index kVelocityDimension = 22;

using Jacobian6 = Eigen::Matrix<double, 6, Eigen::Dynamic>;

Quaternion rotationOf(const pinocchio::SE3& placement)
{
    return Quaternion(placement.rotation());
}

}  // namespace

PinocchioRobotModel::PinocchioRobotModel(
    const std::string& urdf_path,
    WheelModelParameters wheel_parameters,
    NumericalTolerances tolerances,
    const WheelLeggedModelNames& names)
    : RobotModel(static_cast<Eigen::Index>(kJointCount), tolerances),
      wheel_parameters_(wheel_parameters), names_(names)
{
    if (!wheel_parameters_.isValid()) {
        throw std::invalid_argument("Invalid wheel parameters for PinocchioRobotModel.");
    }

    const std::set<std::string> unique_joints(names_.joints.begin(), names_.joints.end());
    const std::set<std::string> unique_frames(names_.wheel_frames.begin(), names_.wheel_frames.end());
    if (unique_joints.size() != names_.joints.size() || unique_joints.count("") ||
        unique_frames.size() != names_.wheel_frames.size() || unique_frames.count("")) {
        throw std::invalid_argument("Joint and wheel frame names must be nonempty and unique.");
    }
    pinocchio::urdf::buildModel(urdf_path, pinocchio::JointModelFreeFlyer(), model_);

    if (model_.nv != kVelocityDimension) {
        throw std::runtime_error(
            "Wheel-legged URDF must produce Pinocchio nv=22; got nv="
            + std::to_string(model_.nv));
    }

    for (std::size_t i = 0; i < joints_.size(); ++i) {
        if (!model_.existJointName(names_.joints[i])) {
            throw std::runtime_error(
                std::string("Missing robot joint: ") + names_.joints[i]);
        }

        joints_[i] = model_.getJointId(names_.joints[i]);

        if (model_.nvs[joints_[i]] != 1) {
            throw std::runtime_error(
                std::string("Joint does not have one velocity DOF: ")
                + names_.joints[i]);
        }
        const auto joint = joints_[i];
        const auto iq = model_.idx_qs[joint];
        const auto iv = model_.idx_vs[joint];
        limits_[i].speed_rad_s = model_.velocityLimit(iv);
        limits_[i].torque_nm = model_.effortLimit(iv);
        if (model_.nqs[joint] == 1) {
            limits_[i].position = JointPositionLimits{model_.lowerPositionLimit(iq), model_.upperPositionLimit(iq)};
        } else if (model_.nqs[joint] != 2) {
            throw std::runtime_error(std::string("Unsupported joint position representation: ") + names_.joints[i]);
        }
        if (!limits_[i].valid()) {
            throw std::runtime_error(std::string("Invalid URDF joint limits: ") + names_.joints[i]);
        }
    }

    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        if (!model_.existFrame(names_.wheel_frames[leg])) {
            throw std::runtime_error(
                std::string("Missing wheel frame: ")
                + names_.wheel_frames[leg]);
        }

        wheel_frames_[leg] = model_.getFrameId(names_.wheel_frames[leg]);

        // The wheel frame rotates with wheel spin. Add another frame at the
        // same axle center, attached to the parent of the wheel-spin joint.
        // This frame keeps the leg orientation before wheel spin.
        const auto wheel_joint = joints_[4 * leg + 3];
        const auto parent_joint = model_.parents[wheel_joint];

        const pinocchio::SE3 placement_on_parent = model_.jointPlacements[wheel_joint]
                                                * model_.frames[wheel_frames_[leg]].placement;

        leg_fixed_frames_[leg] = model_.addFrame(
            pinocchio::Frame(
                std::string(names_.wheel_frames[leg]) + "_leg_fixed",
                parent_joint,
                placement_on_parent,
                pinocchio::OP_FRAME));
    }
}

RobotModelData PinocchioRobotModel::compute(const GeneralizedState& state) const
{
    // Pinocchio free-flyer configuration:
    // [x, y, z, qx, qy, qz, qw, joint configurations...].
    VectorX q = pinocchio::neutral(model_);
    q.head<3>() = state.p_WB;
    q.segment<4>(3) << state.q_WB.x(),
                       state.q_WB.y(),
                       state.q_WB.z(),
                       state.q_WB.w();

    // Pinocchio free-flyer velocity is expressed in the body frame.
    // RobotModel uses world-frame base linear velocity and body-frame
    // base angular velocity.
    const Matrix3 R_BW = state.q_WB.toRotationMatrix().transpose();

    VectorX v = VectorX::Zero(model_.nv);
    v.head<3>() = R_BW * state.v_WB;
    v.segment<3>(3) = state.omega_B;

    MatrixX T = MatrixX::Zero(model_.nv, kVelocityDimension);
    T.block<3, 3>(0, 0) = R_BW;
    T.block<3, 3>(3, 3).setIdentity();

    for (std::size_t i = 0; i < joints_.size(); ++i) {
        const auto joint = joints_[i];
        const Eigen::Index iq = model_.idx_qs[joint];
        const Eigen::Index iv = model_.idx_vs[joint];
        const int nq = model_.nqs[joint];
        const double angle = state.q_joint(
            static_cast<Eigen::Index>(i));

        if (nq == 1) {
            q(iq) = angle;
        } else if (nq == 2) {
            // Pinocchio's unbounded revolute joint representation.
            q.segment<2>(iq) << std::cos(angle), std::sin(angle);
        } else {
            throw std::runtime_error(
                std::string("Unexpected nq for joint ")
                + names_.joints[i] + ": " + std::to_string(nq));
        }

        v(iv) = state.dq_joint(static_cast<Eigen::Index>(i));
        T(iv, 6 + static_cast<Eigen::Index>(i)) = 1.0;
    }

    // If u_dot=0 in RobotModel coordinates, Pinocchio's generalized
    // acceleration still has this nonzero base-linear component because
    // the body frame rotates.
    VectorX Tdot_u = VectorX::Zero(model_.nv);
    Tdot_u.head<3>() = -state.omega_B.cross(R_BW * state.v_WB);

    pinocchio::Data pin_data(model_);
    RobotModelData result{};
    result.wheel_parameters = wheel_parameters_;
    result.base_pose_WB = {state.p_WB, state.q_WB};

    // Dynamics in RobotModel coordinates:
    // M_u u_dot + h_u = generalized force.
    pinocchio::crba(model_, pin_data, q);

    MatrixX M_pin = pin_data.M;
    M_pin.triangularView<Eigen::StrictlyLower>() = M_pin.transpose().triangularView<Eigen::StrictlyLower>();

    const VectorX h_pin = pinocchio::nonLinearEffects(model_, pin_data, q, v);

    result.M = T.transpose() * M_pin * T;
    result.h = T.transpose() * (h_pin + M_pin * Tdot_u);

    // Compute kinematics with u_dot=0 in RobotModel coordinates.
    pinocchio::forwardKinematics(
        model_, pin_data, q, v, Tdot_u);
    pinocchio::updateFramePlacements(model_, pin_data);
    pinocchio::computeJointJacobians(model_, pin_data, q);

    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const auto wheel_frame = wheel_frames_[leg];
        const auto fixed_frame = leg_fixed_frames_[leg];

        Jacobian6 J_wheel_pin = Jacobian6::Zero(6, model_.nv);
        Jacobian6 J_fixed_pin = Jacobian6::Zero(6, model_.nv);

        // LOCAL_WORLD_ALIGNED gives linear velocity at the wheel center
        // expressed in world coordinates.
        pinocchio::getFrameJacobian(model_, pin_data, wheel_frame,
                                    pinocchio::LOCAL_WORLD_ALIGNED, J_wheel_pin);

        pinocchio::getFrameJacobian(model_, pin_data, fixed_frame,
                                    pinocchio::LOCAL_WORLD_ALIGNED, J_fixed_pin);

        const auto wheel_acceleration = pinocchio::getFrameClassicalAcceleration(
                                                    model_, pin_data, wheel_frame,
                                                    pinocchio::LOCAL_WORLD_ALIGNED);

        const auto fixed_acceleration = pinocchio::getFrameClassicalAcceleration(
                                                    model_, pin_data, fixed_frame,
                                                    pinocchio::LOCAL_WORLD_ALIGNED);

        auto& center = result.wheel_center[leg];
        auto& fixed = result.leg_fixed_frame[leg];
        auto& wheel = result.wheel_fixed_frame[leg];

        center.pose_W.position = pin_data.oMf[wheel_frame].translation();
        center.pose_W.orientation = rotationOf(pin_data.oMf[fixed_frame]);
        center.J_W = J_wheel_pin.topRows<3>() * T;
        center.Jdot_u_W = wheel_acceleration.linear();

        fixed.orientation_W = rotationOf(pin_data.oMf[fixed_frame]);
        fixed.J_omega_W = J_fixed_pin.bottomRows<3>() * T;
        fixed.Jdot_u_omega_W = fixed_acceleration.angular();

        wheel.orientation_W = rotationOf(pin_data.oMf[wheel_frame]);
        wheel.J_omega_W = J_wheel_pin.bottomRows<3>() * T;
        wheel.Jdot_u_omega_W = wheel_acceleration.angular();

        result.wheel_axis_y_W[leg] = fixed.orientation_W * Vector3::UnitY();
    }

    pinocchio::centerOfMass(model_, pin_data, q, v, Tdot_u);

    result.com_position_W = pin_data.com[0];
    result.com_velocity_W = pin_data.vcom[0];
    result.Jdot_u_com_W = pin_data.acom[0];

    // centerOfMass() updates data.Jcom when requested separately.
    const MatrixX J_com_pin = pinocchio::jacobianCenterOfMass(model_, pin_data, q);
    result.J_com_W = J_com_pin * T;

    result.S_actuated = MatrixX::Zero(kJointCount, kVelocityDimension);
    result.S_actuated.block(0, 6, kJointCount, kJointCount).setIdentity();

    result.S_floating_base = MatrixX::Zero(6, kVelocityDimension);
    result.S_floating_base.block<6, 6>(0, 0).setIdentity();

    return result;
}

}  // namespace wql
