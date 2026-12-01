#include "legged_interface/trajectory/WheelLeggedWheelTrajectory.hpp"

#include "legged_interface/constraint/TrajectoryConstraints.hpp"

#include <algorithm>
#include <cmath>

namespace wql {
namespace {

using Segment = WheelMotionSpline::Segment;

AffinePoint basis(const WheelMotionSpline& spline, const Segment& segment, double time)
{
    const Eigen::Index count = spline.coefficients.size();
    AffinePoint out{{}, MatrixX::Zero(3, count), MatrixX::Zero(3, count), MatrixX::Zero(3, count)};
    const double u = std::clamp(time / segment.duration, 0.0, 1.0);
    const double inv = 1.0 / segment.duration;
    const auto column = segment.offset;
    if (!segment.contact) {
        for (Eigen::Index i = 0; i < 6; ++i) {
            out.position.middleCols<3>(column + 3 * i) = Matrix3::Identity() * std::pow(u, i);
            if (i >= 1) {
                out.velocity.middleCols<3>(column + 3 * i) = Matrix3::Identity() * (i * std::pow(u, i - 1) * inv);
            }
            if (i >= 2) {
                out.acceleration.middleCols<3>(column + 3 * i) = Matrix3::Identity()
                    * (i * (i - 1) * std::pow(u, i - 2) * inv * inv);
            }
        }
        return out;
    }

    const Vector3 normal = spline.ground_frame.col(2);
    const auto direction = [&](double t) -> Vector3 {
        return Eigen::AngleAxisd(spline.yaw_rate_rad_s * t, normal) * spline.rolling_direction_W;
    };
    out.nominal.p = spline.ground_origin_W;
    out.position.middleCols<2>(column) = spline.ground_frame.leftCols<2>();
    const auto tangent = direction(segment.start + u * segment.duration);
    const Vector3 tangent_rate = spline.yaw_rate_rad_s * normal.cross(tangent);
    // Eq. (4). Quadrature evaluates the same linear input map even at zero
    // yaw, where integrals written as ratios of powers of yaw are singular.
    constexpr std::array nodes{-.906179845938664, -.538469310105683, 0.0, .538469310105683, .906179845938664};
    constexpr std::array weights{.236926885056189, .478628670499366, .568888888888889,
                                  .478628670499366, .236926885056189};
    for (size_t k = 0; k < nodes.size(); ++k) {
        const double s = .5 * u * (1.0 + nodes[k]);
        const Vector3 delta = .5 * u * segment.duration * weights[k] * direction(segment.start + s * segment.duration);
        out.position.middleCols<3>(column + 2) += delta * Eigen::RowVector3d(1.0, s, s * s);
    }
    out.velocity.middleCols<3>(column + 2) = tangent * Eigen::RowVector3d(1.0, u, u * u);
    out.acceleration.middleCols<3>(column + 2) = tangent_rate * Eigen::RowVector3d(1.0, u, u * u)
        + tangent * Eigen::RowVector3d(0.0, inv, 2.0 * u * inv);
    return out;
}

void equate(QPProblem& qp, const MatrixX& map, const VectorX& target)
{
    const auto row = qp.beq.size();
    qp.Aeq.conservativeResize(row + target.size(), Eigen::NoChange);
    qp.beq.conservativeResize(row + target.size());
    qp.Aeq.bottomRows(target.size()) = map;
    qp.beq.tail(target.size()) = target;
}

QPResult invalid(const std::string& message)
{
    return {SolveStatus::InvalidInput, {}, 0.0, 0.0, message};
}

}  // namespace

TrajectoryPoint WheelMotionSpline::sample(double time) const
{
    time = std::clamp(time, 0.0, duration());
    const auto segment = std::find_if(segments.begin(), segments.end(), [&](const Segment& piece) {
        return time < piece.start + piece.duration;
    });
    const auto& piece = segment == segments.end() ? segments.back() : *segment;
    const auto map = basis(*this, piece, time - piece.start);
    return {map.nominal.p + map.position * coefficients,
            map.nominal.v + map.velocity * coefficients,
            map.nominal.a + map.acceleration * coefficients};
}

QPResult optimizeWheelHorizon(const QPSolver& solver, const WheelMotionRequest& req,
                              const WheelTrajectoryWeights& weights, WheelMotionSpline& out)
{
    if (req.segments.empty() || !req.body || !std::isfinite(req.yaw_rate_rad_s)
        || !req.initial.p.allFinite() || !req.initial.v.allFinite() || !req.initial.a.allFinite()
        || !std::isfinite(req.rolling_speed_limit) || req.rolling_speed_limit <= 0.
        || !req.direction_W.allFinite() || !req.ground_normal_W.allFinite() || req.ground_normal_W.norm() < .9) {
        return invalid("Invalid wheel horizon input.");
    }
    WheelMotionSpline spline;
    spline.ground_origin_W = req.ground_origin_W;
    spline.yaw_rate_rad_s = req.yaw_rate_rad_s;
    const Vector3 normal = req.ground_normal_W.normalized();
    const Vector3 tangent = req.direction_W - normal.dot(req.direction_W) * normal;
    if (tangent.norm() < 1e-5) {
        return invalid("Rolling direction is normal to the terrain.");
    }
    spline.rolling_direction_W = tangent.normalized();
    spline.ground_frame << spline.rolling_direction_W, normal.cross(spline.rolling_direction_W), normal;
    double time = 0.0;
    Eigen::Index count = 0;
    for (const auto& segment : req.segments) {
        if (!std::isfinite(segment.duration) || segment.duration <= .02) {
            return invalid("Invalid segment duration.");
        }
        if (segment.contact && !spline.segments.empty() && spline.segments.back().contact) {
            spline.segments.back().duration += segment.duration;
        } else {
            spline.segments.push_back({time, segment.duration, segment.contact, segment.apex_at_end, count});
            count += segment.contact ? 5 : 18;
        }
        time += segment.duration;
    }
    spline.coefficients.resize(count);
    QPProblem qp(count);
    qp.Q.diagonal().array() = 1e-8;
    const auto& first = spline.segments.front();
    const auto start = basis(spline, first, 0.0);
    if (first.contact) {
        const auto plane = spline.ground_frame.leftCols<2>().transpose();
        equate(qp, plane * start.position, plane * (req.initial.p - start.nominal.p));
        // A measured lateral tread velocity has no component in the ideal
        // rolling basis. Inherit the feasible longitudinal boundary speed.
        equate(qp, spline.rolling_direction_W.transpose() * start.velocity,
               VectorX::Constant(1, std::clamp(spline.rolling_direction_W.dot(req.initial.v), -.95 * req.rolling_speed_limit, .95 * req.rolling_speed_limit)));
    } else {
        equate(qp, start.position, req.initial.p);
        equate(qp, start.velocity, req.initial.v);
        equate(qp, start.acceleration, req.initial.a);
    }

    for (size_t i = 0; i < spline.segments.size(); ++i) {
        const auto& segment = spline.segments[i];
        const auto end = basis(spline, segment, segment.duration);
        if (i + 1 < spline.segments.size()) {
            const auto& next = spline.segments[i + 1];
            const auto right = basis(spline, next, 0.0);
            equate(qp, end.position - right.position, right.nominal.p - end.nominal.p);
            equate(qp, end.velocity - right.velocity, Vector3::Zero());
            if (!segment.contact && !next.contact) {
                equate(qp, end.acceleration - right.acceleration, Vector3::Zero());
            }
        }

        constexpr int intervals = 8;
        const double dt = segment.duration / intervals;
        const double start_clearance = normal.dot(req.initial.p - req.ground_origin_W);
        for (int k = 0; k <= intervals; ++k) {
            const double horizon_time = segment.start + dt * k;
            const auto desired = req.body->point(req.neutral_W, horizon_time);
            const auto f = basis(spline, segment, dt * k);
            const double step = (k == 0 || k == intervals) ? .5 * dt : dt;
            addTrackingCost(qp, f.acceleration, f.nominal.a, Vector3::Zero(),
                            step * (segment.contact ? weights.rolling_acceleration : weights.swing_acceleration));
            if (req.previous && horizon_time + req.previous_elapsed <= req.previous->duration()) {
                const auto previous = req.previous->sample(horizon_time + req.previous_elapsed);
                addTrackingCost(qp, f.position, f.nominal.p, previous.p, 45.0 * step);
                addTrackingCost(qp, f.velocity, f.nominal.v, previous.v, .12 * step);
            }
            const auto axes = spline.ground_frame.transpose();
            const Vector3 center = axes * (desired.p - f.nominal.p);
            const Vector3 reach(.23, .235, .14);
            const Vector3 initial_error = axes * (req.initial.p - req.neutral_W);
            // Keep measured extension feasible until this wheel can unload.
            // Recover the nominal box as the wheel enters swing.
            const double recovery = i == 0 && segment.contact ? 1.0
                : std::max(0.0, 1.0 - horizon_time / spline.segments.front().duration);
            const Vector3 allowance = recovery * (initial_error.cwiseAbs() - reach).cwiseMax(0.0);
            addBounds(qp, axes * f.position, center - reach - allowance, center + reach + allowance);
            if (segment.contact) {
                const Vector3 ahead = Eigen::AngleAxisd(req.yaw_rate_rad_s * horizon_time, normal)
                    * spline.rolling_direction_W;
                const auto speed = ahead.transpose() * f.velocity;
                addTrackingCost(qp, speed, VectorX::Zero(1), VectorX::Constant(1, ahead.dot(desired.v)),
                                step * weights.rolling_velocity);
                addTrackingCost(qp, ahead.transpose() * f.position, VectorX::Constant(1, ahead.dot(f.nominal.p)),
                                VectorX::Constant(1, ahead.dot(desired.p)), step * weights.rolling_travel);
                addBounds(qp, speed, VectorX::Constant(1, -req.rolling_speed_limit), VectorX::Constant(1, req.rolling_speed_limit));
            } else {
                const double floor = normal.dot(req.ground_origin_W);
                addBounds(qp, normal.transpose() * f.position,
                          VectorX::Constant(1, floor + std::min(-.002, start_clearance)),
                          VectorX::Constant(1, floor + .12));
            }
        }

        if (segment.apex_at_end) {
            const double floor = normal.dot(req.ground_origin_W);
            const auto height = normal.transpose() * end.position;
            equate(qp, normal.transpose() * end.velocity, VectorX::Zero(1));
            addTrackingCost(qp, height, VectorX::Zero(1), VectorX::Constant(1, floor + req.clearance),
                            weights.swing_clearance);
            addBounds(qp, height, VectorX::Constant(1, floor + req.min_clearance), VectorX::Constant(1, floor + .086));
            if (i + 1 < spline.segments.size() && !spline.segments[i + 1].contact) {
                const auto begin = basis(spline, segment, 0.0);
                const auto& descent = spline.segments[i + 1];
                const auto landing = basis(spline, descent, descent.duration);
                const auto xy = spline.ground_frame.leftCols<2>().transpose();
                addTrackingCost(qp, xy * (end.position - .5 * (begin.position + landing.position)),
                                VectorX::Zero(2), VectorX::Zero(2), weights.swing_clearance);
            }
        }
        if (!segment.contact && (i + 1 == spline.segments.size() || spline.segments[i + 1].contact)) {
            const Vector3 desired = req.body->point(req.neutral_W, segment.start + segment.duration).p
                + req.foothold_feedback_W;
            const auto xy = spline.ground_frame.leftCols<2>().transpose();
            addTrackingCost(qp, xy.row(0) * end.position, VectorX::Zero(1),
                            VectorX::Constant(1, xy.row(0).dot(desired)), weights.touchdown_longitudinal);
            addTrackingCost(qp, xy.row(1) * end.position, VectorX::Zero(1),
                            VectorX::Constant(1, xy.row(1).dot(desired)), weights.touchdown_lateral);
        }
    }
    auto result = solver.solve(qp);
    if (result) {
        spline.coefficients = result.x;
        out = std::move(spline);
    }
    return result;
}

}  // namespace wql
