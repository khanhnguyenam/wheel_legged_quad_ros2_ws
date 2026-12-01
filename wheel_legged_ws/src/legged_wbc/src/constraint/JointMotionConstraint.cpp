#include "legged_wbc/constraint/JointMotionConstraint.hpp"

#include "legged_interface/constraint/TrajectoryConstraints.hpp"

#include <algorithm>

namespace wql {

void constrainJointMotion(QPProblem& qp, const MatrixX& acceleration_map,
                           const VectorX& position, const VectorX& speed,
                           std::span<const JointLimits> limits, double preview_s)
{
    const auto joints = static_cast<Eigen::Index>(limits.size());
    VectorX lower(joints), upper(joints);
    for (Eigen::Index i = 0; i < joints; ++i) {
        const auto& limit = limits[i];
        lower(i) = (-limit.speed_rad_s - speed(i)) / preview_s;
        upper(i) = (limit.speed_rad_s - speed(i)) / preview_s;
        if (!limit.position) {
            continue;
        }
        for (const double s : {preview_s / 2.0, preview_s}) {
            const double nominal = position(i) + s * speed(i);
            const double scale = 2.0 / (s * s);
            lower(i) = std::max(lower(i), scale * (limit.position->lower_rad - nominal));
            upper(i) = std::min(upper(i), scale * (limit.position->upper_rad - nominal));
        }
    }

    // Keep both bounds even when their intersection is empty. The QP must
    // report infeasibility rather than clip into a physically invalid command.
    addBounds(qp, acceleration_map, lower, upper);
}

}  // namespace wql
