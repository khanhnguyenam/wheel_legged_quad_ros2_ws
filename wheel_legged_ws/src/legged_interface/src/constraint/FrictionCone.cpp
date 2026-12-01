#include "legged_interface/constraint/FrictionCone.hpp"

#include <cmath>
#include <stdexcept>

namespace wql {

FrictionCone buildFrictionCone(const Matrix3& R_WC, double friction, double minimum_normal)
{
    if (!R_WC.allFinite() || !(R_WC.transpose() * R_WC).isIdentity(1e-8)
        || R_WC.determinant() <= 0.0 || !std::isfinite(friction) || friction <= 0.0
        || !std::isfinite(minimum_normal) || minimum_normal < 0.0) {
        throw std::invalid_argument("Invalid contact basis or friction bounds.");
    }

    // Inscribe a square in the Coulomb circle at every f_n >= 0.
    // Its corners satisfy sqrt(f_long² + f_lat²) = mu * f_n.
    const double slope = friction / std::sqrt(2.0);
    FrictionRows local;
    local << 1.0, 0.0, -slope,
            -1.0, 0.0, -slope,
             0.0, 1.0, -slope,
             0.0, -1.0, -slope,
             0.0, 0.0, -1.0;
    FrictionBounds maximum = FrictionBounds::Zero();
    maximum(4) = -minimum_normal;
    return {local * R_WC.transpose(), maximum, R_WC, friction};
}

FrictionBounds FrictionCone::residual(const Vector3& force_W) const
{
    return jacobian_W * force_W - upper_bound;
}

double FrictionCone::circularMargin(const Vector3& force_W) const
{
    const Vector3 force_C = R_WC.transpose() * force_W;
    return friction * force_C.z() - force_C.head<2>().norm();
}

}  // namespace wql
