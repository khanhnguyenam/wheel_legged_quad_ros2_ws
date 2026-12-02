#pragma once

#include "legged_interface/WheelLeggedInterface.hpp"
#include "legged_interface/trajectory/CentroidalMpc.hpp"

#include <optional>
#include <future>

namespace wql {

struct HybridReference {
    GaitPattern pattern{GaitPattern::HybridCrawl};
    GaitPhase phase{GaitPhase::Hold};
    LegId swing_leg{LegId::RightFront};
    SupportMask support{true, true, true, true};
    TrajectoryPoint com;
    HeadingSample heading;
    std::optional<TrajectoryPoint> attitude_rpy;
    bool turn_in_progress{};
    bool recover_turn_contacts{};
    std::array<TrajectoryPoint, kLegCount> wheels;
    bool centroidal{};
    double plan_ms{};
    double plan_violation{};
    std::string fault;
    std::string plan_warning;
};

class HybridLocomotion {
public:
    HybridLocomotion(const QPSolver& solver, const LocomotionParameters& parameters,
                     double brake_footprint_preview = 0.0)
        : planner_(solver, parameters), drive_speed_limit_(parameters.drive_speed_limit),
          drive_yaw_rate_limit_(parameters.drive_yaw_rate_limit),
          wheel_legged_trot_transfer_s_(parameters.wheel_legged_trot_transfer_s),
          wheel_legged_trot_swing_s_(parameters.wheel_legged_trot_swing_s),
          brake_footprint_preview_(brake_footprint_preview) {}

    [[nodiscard]] HybridReference update(double time, const LocomotionState& state,
                                         const SupportMask& observed, PlanarCommand command, GaitPattern requested);
    void reset();
    [[nodiscard]] GaitPattern pattern() const { return reference_.pattern; }
    [[nodiscard]] std::array<CentroidalKnot, 6> centroidalHorizon(double time,
                                                               const LocomotionState& state) const;

private:
    void start(GaitPhase phase, double time, const LocomotionState& state, PlanarCommand command);
    void startBrake(double time, const LocomotionState* measured = nullptr);
    void sampleHeading(double time);
    void refreshWheelLegged(double time, const LocomotionState& state, PlanarCommand command);
    [[nodiscard]] LocomotionState wheel_leggedState(const LocomotionState& measured) const;
    [[nodiscard]] double elapsedInPlan(double time) const;
    [[nodiscard]] GaitPhase firstPhase(GaitPattern pattern, PlanarCommand command) const;
    void select(GaitPattern requested);
    void updateSwing(double elapsed, double time, const LocomotionState& state, const SupportMask& observed);
    WheelLeggedInterface planner_;
    double drive_speed_limit_;
    double drive_yaw_rate_limit_;
    double wheel_legged_trot_transfer_s_;
    double wheel_legged_trot_swing_s_;
    double brake_footprint_preview_;
    std::optional<LocomotionPlan> plan_;
    HybridReference reference_;
    double start_time_{};
    double plan_time_{};
    double phase_duration_s_{};
    double last_plan_attempt_{};
    double brake_duration_s_{};
    double phase_heading_rad_{};
    PlanarCommand phase_command_;
    std::optional<Vector3> pivot_center_W_;
    QuinticSpline brake_heading_;
    QuinticSpline touchdown_com_;
    std::array<double, kLegCount> contact_since_{};
    SupportMask left_ground_{};
    std::size_t step_index_{};
    unsigned shift_corrections_{};
    unsigned consecutive_exchanges_{};
    std::size_t stance_setup_index_{};
    bool pawup_done_{};
    bool initialized_{};
    double nominal_com_height_W_{};
    double nominal_clearance_m_{};
    WheelPositions neutral_wheel_offset_W_;
    struct PendingPlan {
        double start{};
        unsigned phase{};
        PlanarCommand command;
        std::future<std::pair<LocomotionPlan, double>> result;
    };
    unsigned phase_generation_{};
    std::optional<PendingPlan> pending_wheel_legged_;
};

}  // namespace wql
