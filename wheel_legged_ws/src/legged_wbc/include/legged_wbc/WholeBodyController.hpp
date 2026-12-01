#pragma once

#include "legged_interface/JointLimits.hpp"
#include "legged_interface/RobotModelData.hpp"
#include "legged_interface/constraint/ContactFrames.hpp"
#include "legged_wbc/HierarchicalQPSolver.hpp"

namespace wql {

struct WbcReference {
    std::array<bool, kLegCount> planned_support{};
    Vector3 com_acceleration_W{Vector3::Zero()};
    Vector3 base_angular_acceleration_B{Vector3::Zero()};
    // Desired Cartesian acceleration of C0 for swing tracking; only the
    // rolling-direction component is tracked for a support wheel.
    std::array<Vector3, kLegCount> wheel_acceleration_W{
        Vector3::Zero(), Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
    std::array<double, kLegCount> swing_spin_acceleration{};
    bool allow_lateral_slip{};
    double minimum_normal_force_n{};
    double rolling_tracking_weight{1.0};
    double com_tracking_weight{1.0};
    VectorX joint_posture_acceleration;  // Optional B2W posture task.
    VectorX joint_posture_weight_scale;
};

struct WbcParameters {
    VectorX torque_limits_nm;
    std::array<double, kLegCount> wheel_radius_m{0.11, 0.11, 0.11, 0.11};
    std::array<double, kLegCount> tread_offset_m{};
    double friction{0.5};
    double joint_preview_s{0.025};
    std::vector<JointLimits> joint_limits;
    double posture_weight{0.08};  // Square-root least-squares weight.
};

struct WbcSolution {
    QPResult status;
    VectorX udot;
    VectorX joint_udot;
    VectorX torque;
    std::array<Vector3, kLegCount> force_W{
        Vector3::Zero(), Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
    double rolling_residual{};
    double dynamics_residual{};
    std::vector<double> level_residuals;
};

struct WbcWheelGeometry {
    ContactFrameResult frame;
    PointKinematics C;
    PointKinematics C0;
    Vector3 rolling_acceleration_W{Vector3::Zero()};
    Vector3 longitudinal_direction_rate_W{Vector3::Zero()};
};

[[nodiscard]] WbcWheelGeometry buildWbcWheelGeometry(
    const RobotModelData& model, const Plane& ground, LegId leg,
    double radius_m, double tread_offset_m = 0.0);

class WholeBodyController {
public:
    WholeBodyController(WbcParameters parameters, const QPSolver& solver);
    [[nodiscard]] WbcSolution solve(const RobotModelData& model, const Plane& ground,
                                    const WbcReference& reference) const;

private:
    WbcParameters parameters_;
    HierarchicalQPSolver hierarchy_;
};

}  // namespace wql
