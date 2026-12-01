#include "legged_interface/trajectory/PlanarArc.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace wql {
namespace {
double sinc(double angle)
{
    if (std::abs(angle) < 1e-4) {
        return 1.0 - angle * angle / 6.0;
    }
    return std::sin(angle) / angle;
}

QuinticSpline planarMotion(double duration, PlanarCommand target, std::optional<PlanarCommand> initial)
{
    const Vector3 end_rate(target.forward_mps, target.yaw_rad_s, 0.0);
    if (!initial) {
        return QuinticSpline(duration, {}, {duration * end_rate});
    }
    const Vector3 start_rate(initial->forward_mps, initial->yaw_rad_s, 0.0);
    // wheel-legged, Eq. (3): a quadratic rolling velocity. Integrate it and
    // impose zero tangential acceleration at the end of the transition.
    return QuinticSpline(duration, {Vector3::Zero(), start_rate, 2.0 * (end_rate - start_rate) / duration},
                         {duration * (start_rate + 2.0 * end_rate) / 3.0, end_rate});
}
}  // namespace

PlanarArc::PlanarArc(double duration, const Vector3& origin_W, const Vector3& forward_W,
                     PlanarCommand command, Vector3 center_correction_W,
                     std::optional<PlanarCommand> initial_twist)
    : motion_(planarMotion(duration, command, initial_twist)),
      correction_progress_(duration, {}, {Vector3::UnitX()}),
      origin_W_(origin_W), forward_W_(forward_W.x(), forward_W.y(), 0.0),
      center_correction_W_(center_correction_W.x(), center_correction_W.y(), 0.0),
      continuous_(initial_twist.has_value()),
      rotates_(command.yaw_rad_s != 0.0 || (initial_twist && initial_twist->yaw_rad_s != 0.0)),
      proportional_rates_(!initial_twist || std::abs(initial_twist->forward_mps * command.yaw_rad_s
          - initial_twist->yaw_rad_s * command.forward_mps) < 1e-12)
{
    if (!origin_W_.allFinite() || !forward_W_.allFinite() || forward_W_.norm() < 1e-8
        || !center_correction_W.allFinite()) {
        throw std::invalid_argument("Invalid planar arc origin, heading or command.");
    }
    forward_W_.normalize();
}

HeadingSample PlanarArc::heading(double time) const
{
    const auto s = motion_.sample(time);
    return {s.p.y(), s.v.y(), s.a.y()};
}

PlanarCommand PlanarArc::twist(double time) const
{
    const auto s = motion_.sample(time);
    return {s.v.x(), s.v.y()};
}

TrajectoryPoint PlanarArc::point(const Vector3& initial_point_W, double time) const
{
    const auto s = motion_.sample(time);
    const auto correction = correction_progress_.sample(time);
    const Vector3 up = Vector3::UnitZ();
    const Vector3 lateral_W = up.cross(forward_W_);
    const Eigen::AngleAxisd rotation(s.p.y(), up);
    const Vector3 forward = rotation * forward_W_;
    const Vector3 offset = rotation * (initial_point_W - origin_W_);
    // Integral of the forward direction, written without dividing by yaw rate.
    Vector3 travel = Vector3::Zero();
    if (proportional_rates_) {
        const double half = s.p.y() / 2.0;
        travel = s.p.x() * sinc(half) * (std::cos(half) * forward_W_ + std::sin(half) * lateral_W);
    } else {
        // Only used while changing curvature. Integrate v(t) [cos(yaw), sin(yaw)]
        // over this short segment using four-point Gauss–Legendre quadrature.
        constexpr std::array nodes{-.8611363115940526, -.3399810435848563,
                                    .3399810435848563, .8611363115940526};
        constexpr std::array weights{.3478548451374539, .6521451548625461,
                                      .6521451548625461, .3478548451374539};
        const double half_time = .5 * std::clamp(time, 0.0, duration());
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            const auto knot = motion_.sample(half_time * (1.0 + nodes[i]));
            travel += half_time * weights[i] * knot.v.x()
                * (std::cos(knot.p.y()) * forward_W_ + std::sin(knot.p.y()) * lateral_W);
        }
    }
    const Vector3 radial_velocity = s.v.y() * up.cross(offset);
    const Vector3 center_velocity = s.v.x() * forward;
    return {origin_W_ + travel + offset + correction.p.x() * center_correction_W_,
            center_velocity + radial_velocity + correction.v.x() * center_correction_W_,
            s.a.x() * forward + correction.a.x() * center_correction_W_
                + s.v.y() * up.cross(center_velocity + radial_velocity) + s.a.y() * up.cross(offset)};
}

TrajectoryPoint PlanarArc::baseOffset(double time) const
{
    auto result = center(time);
    result.p -= origin_W_;
    if (!continuous_) {
        const auto s = correction_progress_.sample(time);
        const Vector3 displacement = center(duration()).p - origin_W_;
        result.p -= s.p.x() * displacement;
        result.v -= s.v.x() * displacement;
        result.a -= s.a.x() * displacement;
    }
    return result;
}

}  // namespace wql
