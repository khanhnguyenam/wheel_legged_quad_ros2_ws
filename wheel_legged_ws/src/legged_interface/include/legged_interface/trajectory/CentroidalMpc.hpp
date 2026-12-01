#pragma once

#include "legged_interface/constraint/TrajectoryConstraints.hpp"
#include "legged_interface/optimization/QPSolver.hpp"

namespace wql {

struct CentroidalState {
    Vector3 com{Vector3::Zero()};
    Vector3 velocity{Vector3::Zero()};
    Vector3 attitude_error_W{Vector3::Zero()};
    Vector3 angular_velocity_W{Vector3::Zero()};
    Matrix3 inertia_at_com_W{Matrix3::Identity()};
    double mass_kg{};
};

struct CentroidalKnot {
    double duration_s{};
    SupportMask contacts{};
    WheelPositions contact_W;
    TrajectoryPoint com_target;
};

struct CentroidalPrediction {
    TrajectoryPoint com;
    Vector3 attitude_error_W{Vector3::Zero()};
    Vector3 angular_velocity_W{Vector3::Zero()};
    Vector3 angular_acceleration_W{Vector3::Zero()};
    WheelPositions force_W;
};

struct CentroidalMpcResult {
    QPResult status;
    std::vector<CentroidalPrediction> knots;
};

// Linearized 3D centroidal dynamics over an explicit contact horizon.
// The wheel planner is responsible for providing nonholonomic contact paths.
[[nodiscard]] CentroidalMpcResult solveCentroidalMpc(
    const QPSolver& solver, const CentroidalState& initial, std::span<const CentroidalKnot> horizon,
    double friction);

}  // namespace wql
