#include "legged_interface/trajectory/WheelLeggedBaseTrajectory.hpp"

#include "legged_interface/constraint/SupportSegment.hpp"
#include "legged_interface/WheelLeggedInterface.hpp"

#include <algorithm>
#include <cmath>

namespace wql {
namespace {

struct BodyKnot {
    AffinePoint com;
    AffinePoint attitude;
    SupportPolygon hull;
    double margin{};
    double initial_relaxation{};
};

SupportPolygon movingSupport(const WheelPositions& points, const SupportMask& support)
{
    if (const auto pair = supportSegment(points, support)) {
        // Centerline plus the B2W tread band gives a finite support region
        // during diagonal stance. The force model still uses two contacts.
        SupportPolygon hull{MatrixX(4, 2), VectorX(4)};
        hull.outward.row(0) = pair->tangent.transpose();
        hull.outward.row(1) = -pair->tangent.transpose();
        hull.outward.row(2) = pair->normal.transpose();
        hull.outward.row(3) = -pair->normal.transpose();
        hull.offset = hull.outward * pair->center + Eigen::Vector4d(pair->half_length, pair->half_length, .016, .016);
        return hull;
    }
    return supportPolygon(points, support);
}

// A quintic endpoint perturbation with zero velocity and acceleration at
// both ends leaves the adjacent segment's derivative constraints intact.
AffinePoint withEndpoints(TrajectoryPoint nominal, double time, double duration,
                          Eigen::Index variables, Eigen::Index start_column, Eigen::Index end_column)
{
    AffinePoint result{nominal, MatrixX::Zero(3, variables), MatrixX::Zero(3, variables),
                         MatrixX::Zero(3, variables)};
    const auto end = QuinticSpline(duration, {}, {Vector3::UnitX()}).sample(time);
    if (start_column >= 0) {
        result.position.middleCols<3>(start_column) = (1.0 - end.p.x()) * Matrix3::Identity();
        result.velocity.middleCols<3>(start_column) = -end.v.x() * Matrix3::Identity();
        result.acceleration.middleCols<3>(start_column) = -end.a.x() * Matrix3::Identity();
    }
    result.position.middleCols<3>(end_column) = end.p.x() * Matrix3::Identity();
    result.velocity.middleCols<3>(end_column) = end.v.x() * Matrix3::Identity();
    result.acceleration.middleCols<3>(end_column) = end.a.x() * Matrix3::Identity();
    return result;
}

TrajectoryPoint evaluate(const AffinePoint& sample, const VectorX& x)
{
    return {sample.nominal.p + sample.position * x, sample.nominal.v + sample.velocity * x,
            sample.nominal.a + sample.acceleration * x};
}

TrajectoryPoint bodyTarget(const PlanarArc& arc, double time, const Vector3& normal)
{
    auto target = arc.center(time);
    const Vector3 origin = arc.center(0.0).p;
    const auto plane_slope = -normal.head<2>() / normal.z();
    target.p.z() += plane_slope.dot(target.p.head<2>() - origin.head<2>());
    target.v.z() += plane_slope.dot(target.v.head<2>());
    target.a.z() += plane_slope.dot(target.a.head<2>());
    return target;
}

TrajectoryPoint cartesian(const PlanarArc& arc, double time, TrajectoryPoint correction, const Vector3& normal)
{
    const auto target = bodyTarget(arc, time, normal);
    correction.p += target.p;
    correction.v += target.v;
    correction.a += target.a;
    return correction;
}

TrajectoryPoint attitude(const PlanarArc& arc, double time, TrajectoryPoint correction)
{
    const auto yaw = arc.heading(time);
    correction.p.z() += yaw.angle_rad;
    correction.v.z() += yaw.rate_rad_s;
    correction.a.z() += yaw.acceleration_rad_s2;
    return correction;
}

}  // namespace

std::pair<Vector3, Vector3> worldAngularMotion(const TrajectoryPoint& euler)
{
    const Eigen::AngleAxisd yaw(euler.p.z(), Vector3::UnitZ());
    const Eigen::AngleAxisd pitch(euler.p.y(), Vector3::UnitY());
    const Vector3 x = (yaw * pitch) * Vector3::UnitX();
    const Vector3 y = yaw * Vector3::UnitY();
    const Vector3 yaw_omega = euler.v.z() * Vector3::UnitZ();
    const Vector3 pitch_omega = euler.v.y() * y;
    const Vector3 omega = euler.v.x() * x + pitch_omega + yaw_omega;
    const Vector3 alpha = euler.a.x() * x + euler.a.y() * y + euler.a.z() * Vector3::UnitZ()
        + euler.v.x() * (yaw_omega + pitch_omega).cross(x) + yaw_omega.cross(pitch_omega);
    return {omega, alpha};
}

Vector3 terrainTilt(const Vector3& normal_W, double yaw_rad)
{
    const Vector3 up_heading = Eigen::AngleAxisd(-yaw_rad, Vector3::UnitZ()) * normal_W;
    return {-std::asin(std::clamp(up_heading.y(), -1.0, 1.0)),
            std::atan2(up_heading.x(), up_heading.z()), 0.0};
}

std::optional<Vector3> gravitoInertialZmp(const BodyMotionSample& body, const Vector3& origin,
                           const Vector3& normal, const Matrix3& inertia_B, double mass)
{
    const auto& euler = body.attitude;
    const Matrix3 rotation = (Eigen::AngleAxisd(euler.p.z(), Vector3::UnitZ())
        * Eigen::AngleAxisd(euler.p.y(), Vector3::UnitY())
        * Eigen::AngleAxisd(euler.p.x(), Vector3::UnitX())).toRotationMatrix();
    const Matrix3 inertia_W = rotation * inertia_B * rotation.transpose();
    const auto [omega, alpha] = worldAngularMotion(euler);
    const Vector3 force = mass * (Vector3(0.0, 0.0, -9.81) - body.com.a);
    const double denominator = normal.dot(force);
    if (!std::isfinite(denominator) || denominator >= -1e-3) {
        return std::nullopt;
    }
    const Vector3 momentum_rate = inertia_W * alpha + omega.cross(inertia_W * omega);
    const Vector3 moment = (body.com.p - origin).cross(force) - momentum_rate;
    const Vector3 zmp = origin + normal.cross(moment) / denominator;
    return zmp.allFinite() ? std::optional<Vector3>(zmp) : std::nullopt;
}

BodyMotionSample BodyMotionSpline::sample(double time) const
{
    const auto next = std::find_if(segments.begin(), segments.end(), [time](const Segment& segment) {
        return time < segment.start + segment.com.duration();
    });
    const auto& segment = next == segments.end() ? segments.back() : *next;
    const double local = time - segment.start;
    return {cartesian(*nominal, time, segment.com.sample(local), ground_normal_W),
            attitude(*nominal, time, segment.attitude.sample(local))};
}

QPResult optimizeBodyHorizon(const QPSolver& solver, const BodyMotionRequest& req,
                              const BaseTrajectoryWeights& weights, BodyMotionSpline& out)
{
    const auto failure = [](SolveStatus status, const std::string& message) {
        return QPResult{status, {}, 0.0, 0.0, message};
    };
    if (req.support.empty() || !req.wheels || !req.nominal || !std::isfinite(req.mass_kg) || req.mass_kg <= 0.0
        || !req.inertia_B.allFinite() || !req.ground_normal_W.allFinite() || req.ground_normal_W.z() < .6) {
        return failure(SolveStatus::InvalidInput, "Invalid body horizon input.");
    }
    const Vector3 normal = req.ground_normal_W.normalized();
    const Vector3 tangent = normal.unitOrthogonal();
    Matrix3 plane;
    plane << tangent, normal.cross(tangent), normal;
    const auto xy = plane.leftCols<2>().transpose();
    const Eigen::Index n = 6 * req.support.size();
    QPProblem objective(n);
    objective.Q.diagonal().array() = 1e-8;

    const Vector3 height_delta(0.0, 0.0, req.height_W - req.initial.com.p.z());
    const auto arc0 = bodyTarget(*req.nominal, 0.0, normal);
    TrajectoryPoint com_start{req.initial.com.p - arc0.p, req.initial.com.v - arc0.v, req.initial.com.a - arc0.a};
    auto attitude_start = req.initial.attitude;
    const auto yaw0 = req.nominal->heading(0.0);
    attitude_start.v.z() -= yaw0.rate_rad_s;
    attitude_start.a.z() -= yaw0.acceleration_rad_s2;
    const Vector3 tilt_target = terrainTilt(normal, req.yaw_origin_rad);
    std::vector<BodyMotionSpline::Segment> baseline;
    std::vector<BodyKnot> samples;
    double time = 0.0;
    for (size_t i = 0; i < req.support.size(); ++i) {
        const auto& interval = req.support[i];
        if (!std::isfinite(interval.duration) || interval.duration <= .02) {
            return failure(SolveStatus::InvalidInput, "Invalid base segment duration.");
        }
        baseline.push_back({time, QuinticSpline(interval.duration, com_start, {height_delta}),
                            QuinticSpline(interval.duration, attitude_start, {tilt_target})});
        constexpr int steps = 8;
        const double dt = interval.duration / steps;
        const auto end_col = static_cast<Eigen::Index>(6 * i);
        const auto start_col = end_col - 6;
        for (int k = 0; k <= steps; ++k) {
            const double local = dt * k;
            const double t = time + local;
            const double step = (k == 0 || k == steps) ? .5 * dt : dt;
            const auto nominal_com = cartesian(*req.nominal, t, baseline.back().com.sample(local), normal);
            const auto nominal_attitude = attitude(*req.nominal, t, baseline.back().attitude.sample(local));
            auto com = withEndpoints(nominal_com, local, interval.duration, n, start_col, end_col);
            auto angles = withEndpoints(nominal_attitude, local, interval.duration, n,
                                        i ? start_col + 3 : -1, end_col + 3);
            const auto target = bodyTarget(*req.nominal, t, normal);
            addTrackingCost(objective, com.position, nominal_com.p, target.p + height_delta,
                            step * weights.displacement);
            addTrackingCost(objective, com.velocity, nominal_com.v, target.v,
                            step * weights.velocity);
            addTrackingCost(objective, com.acceleration, nominal_com.a, Vector3::Zero(),
                            step * weights.acceleration);
            const auto yaw = req.nominal->heading(t);
            addTrackingCost(objective, angles.position, nominal_attitude.p,
                            tilt_target + yaw.angle_rad * Vector3::UnitZ(), 65.0 * step);
            addTrackingCost(objective, angles.velocity, nominal_attitude.v, Vector3(0.0, 0.0, yaw.rate_rad_s), 3.0 * step);
            addTrackingCost(objective, angles.acceleration, nominal_attitude.a, Vector3::Zero(), .4 * step);
            if (req.previous && t + req.previous_elapsed <= req.previous->segments.back().start
                                  + req.previous->segments.back().com.duration()) {
                const auto old = req.previous->sample(t + req.previous_elapsed);
                addTrackingCost(objective, com.position, nominal_com.p, old.com.p, 18.0 * step);
                addTrackingCost(objective, com.velocity, nominal_com.v, old.com.v, .25 * step);
                addTrackingCost(objective, angles.velocity, nominal_attitude.v, old.attitude.v, 1.5 * step);
            }
            WheelPositions points;
            for (size_t j = 0; j < points.size(); ++j) {
                points[j] = plane.transpose() * ((*req.wheels)[j].sample(t).p - req.ground_origin_W);
            }
            if (k == steps && i + 1 < req.support.size() && req.support[i + 1].entry_margin_m > 0.) {
                Vector3 center = Vector3::Zero();
                unsigned count = 0;
                for (size_t j = 0; j < points.size(); ++j) {
                    if (req.support[i + 1].contact[j]) {
                        center += points[j];
                        ++count;
                    }
                }
                if (count >= 3) {
                    const Eigen::Vector2d target = .70 * center.head<2>() / count
                        + .30 * xy * (nominal_com.p - req.ground_origin_W);
                    addTrackingCost(objective, xy * com.position, xy * (nominal_com.p - req.ground_origin_W),
                                    target, 35.0);
                }
            }
            const auto hull = movingSupport(points, interval.contact);
            if (!hull.valid()) {
                return failure(SolveStatus::InvalidInput, "Degenerate wheel-legged support hull.");
            }
            const bool pair = std::count(interval.contact.begin(), interval.contact.end(), true) == 2;
            const double margin = pair ? .004 : (k == 0 ? std::max(interval.entry_margin_m, req.support_margin_m)
                                                         : req.support_margin_m);
            samples.push_back({std::move(com), std::move(angles), hull, margin, 0.0});
        }
        time += interval.duration;
        com_start = {height_delta};
        attitude_start = {tilt_target};
    }

    const auto edgeValues = [&](const BodyKnot& knot, const VectorX& values) -> VectorX {
        BodyMotionSample body{evaluate(knot.com, values), evaluate(knot.attitude, values)};
        body.attitude.p.z() += req.yaw_origin_rad;
        const auto zmp = gravitoInertialZmp(body, req.ground_origin_W, normal, req.inertia_B, req.mass_kg);
        if (!zmp) {
            return VectorX::Constant(knot.hull.offset.size(), 10.0);
        }
        return knot.hull.outward * (xy * (*zmp - req.ground_origin_W)) - knot.hull.offset
            + VectorX::Constant(knot.hull.offset.size(), knot.margin - knot.initial_relaxation);
    };
    VectorX x = VectorX::Zero(n);
    const double initial_error = std::max(0.0, edgeValues(samples.front(), x).maxCoeff());
    samples.front().initial_relaxation = initial_error + 1e-7;
    for (auto& knot : samples) {
        const auto accel = normal.transpose() * knot.com.acceleration;
        const double nominal_accel = normal.dot(knot.com.nominal.a);
        addBounds(objective, accel, VectorX::Constant(1, -4.0 - nominal_accel),
                  VectorX::Constant(1, 4.0 - nominal_accel));
    }
    VectorX box(n);
    for (Eigen::Index i = 0; i < n; i += 6) {
        box.segment<6>(i) << .18, .18, .032, .12, .12, .10;
    }
    addBounds(objective, MatrixX::Identity(n, n), -box, box);

    QPResult result;
    for (int iteration = 0; iteration < 6; ++iteration) {
        QPProblem qp = objective;
        const auto row_start = qp.bineq.size();
        Eigen::Index edges = 0;
        for (const auto& knot : samples) {
            edges += knot.hull.offset.size();
        }
        qp.Aineq.conservativeResize(row_start + edges, Eigen::NoChange);
        qp.bineq.conservativeResize(row_start + edges);
        auto row = row_start;
        for (const auto& knot : samples) {
            const VectorX value = edgeValues(knot, x);
            MatrixX gradient(value.size(), n);
            for (Eigen::Index j = 0; j < n; ++j) {
                constexpr double epsilon = 1e-5;
                VectorX varied = x;
                varied(j) += epsilon;
                gradient.col(j) = (edgeValues(knot, varied) - value) / epsilon;
            }
            qp.Aineq.middleRows(row, value.size()) = gradient;
            qp.bineq.segment(row, value.size()) = gradient * x - value;
            row += value.size();
        }
        result = solver.solve(qp);
        if (!result) {
            return result;
        }
        const auto change = (result.x - x).lpNorm<Eigen::Infinity>();
        x = result.x;
        result.inequality_violation = 0.0;
        for (const auto& knot : samples) {
            result.inequality_violation = std::max(result.inequality_violation, edgeValues(knot, x).maxCoeff());
        }
        if (result.inequality_violation <= 2e-6 && change < 5e-4) {
            break;
        }
    }
    if (result.inequality_violation > 2e-6) {
        return failure(SolveStatus::Failed, "Nonlinear ZMP residual after SQP.");
    }

    out.nominal = *req.nominal;
    out.ground_normal_W = normal;
    out.segments.clear();
    for (size_t i = 0; i < baseline.size(); ++i) {
        const auto& nominal = baseline[i];
        const double T = nominal.com.duration();
        auto begin = nominal.com.sample(0.0);
        auto end = nominal.com.sample(T);
        auto angle_begin = nominal.attitude.sample(0.0);
        auto angle_end = nominal.attitude.sample(T);
        if (i != 0) {
            begin.p += x.segment<3>(6 * (i - 1));
            angle_begin.p += x.segment<3>(6 * (i - 1) + 3);
        }
        end.p += x.segment<3>(6 * i);
        angle_end.p += x.segment<3>(6 * i + 3);
        out.segments.push_back({nominal.start, QuinticSpline(T, begin, end), QuinticSpline(T, angle_begin, angle_end)});
    }
    return result;
}

}  // namespace wql
