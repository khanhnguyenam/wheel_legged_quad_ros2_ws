#pragma once

#include "legged_common/Validation.hpp"

namespace wql {

struct TrajectoryPoint {
    Vector3 p{Vector3::Zero()};
    Vector3 v{Vector3::Zero()};
    Vector3 a{Vector3::Zero()};
};

class QuinticSpline {
public:
    QuinticSpline() = default;
    QuinticSpline(double duration, const TrajectoryPoint& start, const TrajectoryPoint& end);
    [[nodiscard]] TrajectoryPoint sample(double time) const;
    [[nodiscard]] double duration() const { return duration_; }

private:
    double duration_{1.0};
    Eigen::Matrix<double, 3, 6> coefficient_{Eigen::Matrix<double, 3, 6>::Zero()};
};

struct AffinePoint {
    TrajectoryPoint nominal;
    MatrixX position;
    MatrixX velocity;
    MatrixX acceleration;
};

// An affine spline uses the trajectory at x=0 and its per-variable
// increments. This keeps boundary conditions exact during QP assembly.
class AffineSpline {
public:
    AffineSpline(QuinticSpline nominal, std::vector<QuinticSpline> increments);
    [[nodiscard]] AffinePoint sample(double time) const;

private:
    QuinticSpline nominal_;
    std::vector<QuinticSpline> increments_;
};

}  // namespace wql
