#include "legged_interface/constraint/WheelWorkspaceConstraint.hpp"

#include <algorithm>
#include <cmath>

namespace wql {

void constrainRollingTravel(QPProblem& qp, double duration, double speed)
{
    const double extent = std::min(0.11, std::abs(speed) * duration * 1.1);
    addBounds(qp, MatrixX::Identity(1, 1), VectorX::Constant(1, speed < 0.0 ? -extent : 0.0),
              VectorX::Constant(1, speed > 0.0 ? extent : 0.0));
}

void constrainSwingTarget(QPProblem& qp, double min_clearance_m, double lateral_limit_m)
{
    addBounds(qp, Matrix3::Identity(), Vector3(-0.105, -lateral_limit_m, min_clearance_m),
              Vector3(0.105, lateral_limit_m, 0.086));
}

void constrainSwingWorkspace(QPProblem& qp, const AffinePoint& point,
                             const Vector3& lift_off, double touchdown_z)
{
    const Vector3 p = point.nominal.p - lift_off;
    const double lower_z = std::min(0.0, touchdown_z - lift_off.z()) - 1e-5;
    addBounds(qp, point.position, Vector3(-0.13, -0.13, lower_z) - p,
              Vector3(0.13, 0.13, 0.105) - p);
}

}  // namespace wql
