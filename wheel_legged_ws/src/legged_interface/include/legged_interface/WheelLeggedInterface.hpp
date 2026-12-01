#pragma once

#include "legged_interface/constraint/TrajectoryConstraints.hpp"
#include "legged_interface/cost/BaseTrajectoryCost.hpp"
#include "legged_interface/cost/WheelTrajectoryCost.hpp"
#include "legged_interface/optimization/QPSolver.hpp"
#include "legged_interface/trajectory/PlanarArc.hpp"
#include "legged_interface/trajectory/WheelLeggedBaseTrajectory.hpp"
#include "legged_interface/trajectory/WheelLeggedWheelTrajectory.hpp"

namespace wql {

struct LocomotionState {
    TrajectoryPoint com;
    WheelPositions wheel_contact_W{Vector3::Zero(), Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
    WheelPositions rolling_direction_W{Vector3::Zero(), Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
    Vector3 forward_W{Vector3::UnitX()};
    double ground_z{};
    double base_tilt_rad{};
    double measured_heading_rad{};  // Relative to the stance heading at activation.
    std::optional<WheelPositions> neutral_wheel_offset_W;
    std::optional<double> com_end_height_W;
    std::optional<Vector3> pivot_center_W;
    std::optional<PlanarCommand> drive_initial_twist;
    WheelPositions wheel_velocity_W{Vector3::Zero(), Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
    WheelPositions wheel_acceleration_W{Vector3::Zero(), Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
    TrajectoryPoint base_angles;
    Plane terrain;
    Matrix3 inertia_B{Matrix3::Identity()};
    double mass_kg{};
};

struct LocomotionParameters {
    double drive_speed_limit{0.50};
    double drive_yaw_rate_limit{0.25};
    double trot_speed_limit{0.075};
    double trot_reverse_speed_limit{0.045};
    double roll_speed_limit{0.09};
    double swing_roll_limit{0.045};
    double yaw_rate_limit{0.30};
    double swing_yaw_rate_limit{0.18};
    double pair_yaw_rate_limit{0.14};
    double touchdown_step_m{0.055};
    double swing_height_m{0.055};
    double min_swing_height_m{0.041};
    double support_margin_m{0.018};
    double shift_margin_m{0.082};
    double wheel_legged_trot_transfer_s{1.20};
    double wheel_legged_trot_swing_s{0.76};
    double wheel_legged_preview_s{0.70};
    double wheel_legged_wheel_speed_limit_mps{0.55};
    WheelTrajectoryWeights wheel_cost;
    BaseTrajectoryWeights base_cost;
};

struct WheelTrajectory {
    QuinticSpline first;
    QuinticSpline second;
    bool airborne{};
    double apex_hold_s{};
    std::optional<PlanarArc> rolling_arc{};
    Vector3 arc_start_W{Vector3::Zero()};
    std::optional<WheelMotionSpline> motion_horizon{};
    [[nodiscard]] TrajectoryPoint sample(double time) const;
};

struct LocomotionPlan {
    QPResult status;
    GaitSchedule gait;
    QuinticSpline com;
    std::optional<PlanarArc> turn;
    std::optional<BodyMotionSpline> body_horizon{};
    std::optional<LegId> limited_wheel{};

    [[nodiscard]] HeadingSample heading(double time) const;
    [[nodiscard]] TrajectoryPoint sampleCom(double time) const;
    std::array<WheelTrajectory, kLegCount> wheels;
};

// Dispatches the per-phase planners and the wheel-legged receding-horizon planner.
class WheelLeggedInterface {
public:
    WheelLeggedInterface(const QPSolver& solver, LocomotionParameters parameters);
    [[nodiscard]] LocomotionPlan plan(const LocomotionState& state, const GaitSchedule& gait,
                                      PlanarCommand command, const LocomotionPlan* previous = nullptr,
                                      double previous_elapsed = 0.0) const;
    [[nodiscard]] LocomotionPlan plan(const LocomotionState& state, const GaitSchedule& gait,
                                      double forward_velocity_mps) const
    {
        return plan(state, gait, {forward_velocity_mps, 0.0});
    }

private:
    [[nodiscard]] LocomotionPlan planWheelLegged(const LocomotionState& state, const GaitSchedule& gait,
                                    PlanarCommand command, const LocomotionPlan* previous,
                                    double previous_elapsed) const;
    const QPSolver& solver_;
    LocomotionParameters parameters_;
};

}  // namespace wql
