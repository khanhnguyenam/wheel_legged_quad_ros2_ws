#pragma once

#include "legged_common/Validation.hpp"

namespace wql {

using FrictionRows = Eigen::Matrix<double, 5, 3>;
using FrictionBounds = Eigen::Matrix<double, 5, 1>;

struct FrictionCone {
    FrictionRows jacobian_W;
    FrictionBounds upper_bound;
    Matrix3 R_WC;
    double friction;

    // The QP uses g(f) <= 0. For these affine rows, dg/df is jacobian_W
    // and d²g/df² is zero. Circular margin is positive inside the true cone.
    [[nodiscard]] FrictionBounds residual(const Vector3& force_W) const;
    [[nodiscard]] double circularMargin(const Vector3& force_W) const;
};

// R_WC columns are rolling, lateral and outward terrain normal.
// The normal force and minimum are in N, or both normalized by mass.
[[nodiscard]] FrictionCone buildFrictionCone(const Matrix3& R_WC, double friction,
                                             double minimum_normal = 0.0);

}  // namespace wql
