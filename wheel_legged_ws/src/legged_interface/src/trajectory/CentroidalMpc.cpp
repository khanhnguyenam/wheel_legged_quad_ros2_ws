#include "legged_interface/trajectory/CentroidalMpc.hpp"

#include "legged_interface/constraint/CentroidalContactConstraint.hpp"
#include "legged_interface/cost/CentroidalTrackingCost.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

namespace wql {
namespace {

constexpr Eigen::Index kStateSize = 12;
constexpr double kGravity = 9.81;
using Allocation = std::array<Eigen::Index, kLegCount>;

struct PredictionMap {
    VectorX state;
    MatrixX jacobian;
    MatrixX acceleration;
    MatrixX angular_acceleration;
};

CentroidalMpcResult invalid()
{
    CentroidalMpcResult result;
    result.status = {SolveStatus::InvalidInput, {}, 0.0, 0.0, "Invalid centroidal state or horizon."};
    return result;
}

}  // namespace

CentroidalMpcResult solveCentroidalMpc(const QPSolver& solver, const CentroidalState& initial,
                                        std::span<const CentroidalKnot> horizon, double friction)
{
    if (horizon.empty() || horizon.size() > 30 || !initial.com.allFinite() || !initial.velocity.allFinite()
        || !initial.attitude_error_W.allFinite() || !initial.angular_velocity_W.allFinite()
        || !std::isfinite(initial.mass_kg) || initial.mass_kg <= 0.0
        || !std::isfinite(friction) || friction <= 0.0 || !initial.inertia_at_com_W.allFinite()
        || !initial.inertia_at_com_W.isApprox(initial.inertia_at_com_W.transpose())) {
        return invalid();
    }
    const Eigen::LLT<Matrix3> inertia(initial.inertia_at_com_W);
    if (inertia.info() != Eigen::Success) {
        return invalid();
    }
    std::vector<Allocation> allocation;
    Eigen::Index variables = 0;
    for (const auto& knot : horizon) {
        if (!std::isfinite(knot.duration_s) || knot.duration_s < .002 || knot.duration_s > .5
            || !knot.com_target.p.allFinite() || !knot.com_target.v.allFinite()) {
            return invalid();
        }
        Allocation columns;
        columns.fill(-1);
        for (std::size_t i = 0; i < kLegCount; ++i) {
            if (knot.contacts[i]) {
                if (!knot.contact_W[i].allFinite()) {
                    return invalid();
                }
                columns[i] = variables;
                variables += 3;
            }
        }
        allocation.push_back(columns);
    }

    QPProblem qp(std::max<Eigen::Index>(variables, 1));
    qp.Q.diagonal().setConstant(.014);
    VectorX x(kStateSize);
    x << initial.com, initial.velocity, initial.attitude_error_W, initial.angular_velocity_W;
    MatrixX J = MatrixX::Zero(kStateSize, qp.c.size());
    std::vector<PredictionMap> maps;
    const Vector3 gravity(0., 0., -kGravity);
    double time = 0.;
    for (std::size_t k = 0; k < horizon.size(); ++k) {
        const auto& knot = horizon[k];
        const double dt = knot.duration_s;
        const double half_dt2 = 0.5 * dt * dt;
        const auto contact_count = std::count(knot.contacts.begin(), knot.contacts.end(), true);
        MatrixX linear = MatrixX::Zero(3, qp.c.size());
        MatrixX angular = MatrixX::Zero(3, qp.c.size());
        for (std::size_t i = 0; i < kLegCount; ++i) {
            const auto col = allocation[k][i];
            if (col < 0) {
                continue;
            }
            linear.middleCols<3>(col).setIdentity();
            qp.c(col + 2) = -0.014 * kGravity / contact_count;
            // Use a local prediction from the measured CoM for the linearization.
            const Vector3 center = initial.com + std::min(time, .22) * initial.velocity;
            angular.middleCols<3>(col) = inertia.solve(initial.mass_kg * skew(knot.contact_W[i] - center));
            constrainContactAcceleration(qp, col, friction);
        }
        x.segment<3>(0) += dt * x.segment<3>(3) + half_dt2 * gravity;
        x.segment<3>(3) += dt * gravity;
        x.segment<3>(6) += dt * x.segment<3>(9);
        J.middleRows<3>(0) += dt * J.middleRows<3>(3) + half_dt2 * linear;
        J.middleRows<3>(3) += dt * linear;
        J.middleRows<3>(6) += dt * J.middleRows<3>(9) + half_dt2 * angular;
        J.middleRows<3>(9) += dt * angular;
        addCentroidalTracking(qp, J, x, knot, k + 1 == horizon.size());
        maps.push_back({x, J, std::move(linear), std::move(angular)});
        time += dt;
    }

    CentroidalMpcResult result;
    result.status = variables == 0
        ? QPResult{SolveStatus::Optimal, VectorX::Zero(1), 0.0, 0.0, {}}
        : solver.solve(qp);
    if (!result.status) {
        return result;
    }
    for (std::size_t k = 0; k < maps.size(); ++k) {
        const auto& map = maps[k];
        const VectorX y = map.state + map.jacobian * result.status.x;
        CentroidalPrediction prediction;
        prediction.com = {y.segment<3>(0), y.segment<3>(3),
                          map.acceleration * result.status.x + gravity};
        prediction.attitude_error_W = y.segment<3>(6);
        prediction.angular_velocity_W = y.segment<3>(9);
        prediction.angular_acceleration_W = map.angular_acceleration * result.status.x;
        prediction.force_W.fill(Vector3::Zero());
        for (std::size_t i = 0; i < kLegCount; ++i) {
            const auto col = allocation[k][i];
            if (col >= 0) {
                prediction.force_W[i] = initial.mass_kg * result.status.x.segment<3>(col);
            }
        }
        result.knots.push_back(prediction);
    }
    return result;
}

}  // namespace wql
