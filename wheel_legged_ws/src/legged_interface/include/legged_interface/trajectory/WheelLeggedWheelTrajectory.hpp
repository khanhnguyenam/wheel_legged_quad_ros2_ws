#pragma once

#include "legged_interface/cost/WheelTrajectoryCost.hpp"
#include "legged_interface/optimization/QPSolver.hpp"
#include "legged_interface/trajectory/PlanarArc.hpp"

#include <span>

namespace wql {

struct WheelMotionSegment {
    double duration{};
    bool contact{};
    bool apex_at_end{};
};

// All coefficients are time-normalized. For a contact segment the five
// coefficients are the initial plane position and three longitudinal speeds.
struct WheelMotionSpline {
    struct Segment {
        double start{};
        double duration{};
        bool contact{};
        bool apex_at_end{};
        Eigen::Index offset{};
    };

    std::vector<Segment> segments;
    VectorX coefficients;
    Vector3 ground_origin_W{Vector3::Zero()};
    Matrix3 ground_frame{Matrix3::Identity()};
    Vector3 rolling_direction_W{Vector3::UnitX()};
    double yaw_rate_rad_s{};

    [[nodiscard]] TrajectoryPoint sample(double time) const;
    [[nodiscard]] double duration() const { return segments.back().start + segments.back().duration; }
};

struct WheelMotionRequest {
    std::span<const WheelMotionSegment> segments;
    TrajectoryPoint initial;
    Vector3 neutral_W{Vector3::Zero()};
    Vector3 direction_W{Vector3::UnitX()};
    Vector3 ground_origin_W{Vector3::Zero()};
    Vector3 ground_normal_W{Vector3::UnitZ()};
    Vector3 foothold_feedback_W{Vector3::Zero()};
    const PlanarArc* body{};
    const WheelMotionSpline* previous{};
    double previous_elapsed{};
    double yaw_rate_rad_s{};
    double clearance{.055};
    double min_clearance{.041};
    double rolling_speed_limit{.55};
};

[[nodiscard]] QPResult optimizeWheelHorizon(const QPSolver& solver, const WheelMotionRequest& request,
                                  const WheelTrajectoryWeights& weights, WheelMotionSpline& out);

}  // namespace wql
