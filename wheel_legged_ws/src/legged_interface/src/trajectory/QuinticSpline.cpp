#include "legged_interface/trajectory/QuinticSpline.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace wql {

QuinticSpline::QuinticSpline(double duration, const TrajectoryPoint& start, const TrajectoryPoint& end)
    : duration_(duration)
{
    if (!std::isfinite(duration) || duration <= 0.0) {
        throw std::invalid_argument("Spline duration must be finite and positive.");
    }
    coefficient_.col(0) = start.p;
    coefficient_.col(1) = duration * start.v;
    coefficient_.col(2) = 0.5 * duration * duration * start.a;
    const Vector3 dp = end.p - coefficient_.leftCols<3>().rowwise().sum();
    const Vector3 dv = duration * end.v - coefficient_.col(1) - 2.0 * coefficient_.col(2);
    const Vector3 da = duration * duration * (end.a - start.a);
    coefficient_.col(3) = 10.0 * dp - 4.0 * dv + 0.5 * da;
    coefficient_.col(4) = -15.0 * dp + 7.0 * dv - da;
    coefficient_.col(5) = 6.0 * dp - 3.0 * dv + 0.5 * da;
}

TrajectoryPoint QuinticSpline::sample(double time) const
{
    const double s = std::clamp(time / duration_, 0.0, 1.0);
    Eigen::Matrix<double, 6, 1> p, v, a;
    p << 1, s, s*s, s*s*s, s*s*s*s, s*s*s*s*s;
    v << 0, 1, 2*s, 3*s*s, 4*s*s*s, 5*s*s*s*s;
    a << 0, 0, 2, 6*s, 12*s*s, 20*s*s*s;
    return {coefficient_ * p, coefficient_ * v / duration_,
            coefficient_ * a / (duration_ * duration_)};
}

AffineSpline::AffineSpline(QuinticSpline nominal, std::vector<QuinticSpline> increments)
    : nominal_(std::move(nominal)), increments_(std::move(increments)) {}

AffinePoint AffineSpline::sample(double time) const
{
    const auto count = static_cast<Eigen::Index>(increments_.size());
    AffinePoint result{nominal_.sample(time), MatrixX(3, count), MatrixX(3, count), MatrixX(3, count)};
    for (Eigen::Index i = 0; i < count; ++i) {
        const auto value = increments_[i].sample(time);
        result.position.col(i) = value.p;
        result.velocity.col(i) = value.v;
        result.acceleration.col(i) = value.a;
    }
    return result;
}

}  // namespace wql
