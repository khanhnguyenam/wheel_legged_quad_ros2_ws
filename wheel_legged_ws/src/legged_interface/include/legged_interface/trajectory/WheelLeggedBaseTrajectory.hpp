#pragma once

#include "legged_interface/cost/BaseTrajectoryCost.hpp"
#include "legged_interface/initialization/GaitSchedule.hpp"
#include "legged_interface/optimization/QPSolver.hpp"

namespace wql {

struct WheelTrajectory;

struct BodySupportInterval {
    double duration{};
    SupportMask contact{};
    double entry_margin_m{};
};

struct BodyMotionSample {
    TrajectoryPoint com;
    TrajectoryPoint attitude;  // Roll, pitch and yaw relative to the plan heading.
};

struct BodyMotionSpline {
    struct Segment {
        double start{};
        QuinticSpline com;
        QuinticSpline attitude;
    };
    std::vector<Segment> segments;
    std::optional<PlanarArc> nominal;
    Vector3 ground_normal_W{Vector3::UnitZ()};
    [[nodiscard]] BodyMotionSample sample(double time) const;
};

struct BodyMotionRequest {
    std::span<const BodySupportInterval> support;
    const std::array<WheelTrajectory, kLegCount>* wheels{};
    const PlanarArc* nominal{};
    BodyMotionSample initial;
    const BodyMotionSpline* previous{};
    double previous_elapsed{};
    double yaw_origin_rad{};
    double height_W{};
    Vector3 ground_origin_W{Vector3::Zero()};
    Vector3 ground_normal_W{Vector3::UnitZ()};
    Matrix3 inertia_B{Matrix3::Identity()};
    double mass_kg{};
    double support_margin_m{.012};
};

// Angular rates and accelerations in the inertial frame for Rz Ry Rx.
[[nodiscard]] std::pair<Vector3, Vector3> worldAngularMotion(const TrajectoryPoint& euler);
[[nodiscard]] Vector3 terrainTilt(const Vector3& normal_W, double yaw_rad);
[[nodiscard]] std::optional<Vector3> gravitoInertialZmp(const BodyMotionSample& body,
                           const Vector3& ground_origin_W, const Vector3& ground_normal_W,
                           const Matrix3& inertia_B, double mass_kg);
[[nodiscard]] QPResult optimizeBodyHorizon(const QPSolver& solver, const BodyMotionRequest& request,
                                 const BaseTrajectoryWeights& weights, BodyMotionSpline& out);

}  // namespace wql
