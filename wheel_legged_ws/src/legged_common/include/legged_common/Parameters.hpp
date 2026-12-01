#pragma once

#include "legged_common/Types.hpp"

#include <array>
#include <cmath>

namespace wql {

    struct NumericalTolerances {
        double minimum_norm{1.0e-12};
        double rotation{1.0e-10};
        double symmetry{1.0e-10};
        double positive_semidefinite{1.0e-10};
        double residual{1.0e-8};

        [[nodiscard]] bool isValid() const noexcept
        {
            return std::isfinite(minimum_norm) && minimum_norm > 0.0
                && std::isfinite(rotation) && rotation > 0.0 && rotation < 1.0
                && std::isfinite(symmetry) && symmetry >= 0.0
                && std::isfinite(positive_semidefinite)
                && positive_semidefinite >= 0.0
                && std::isfinite(residual) && residual > 0.0;
        }
    };

    // Lengths used by SE25 Eq. (11). The same instance must parameterize
    // the robot kinematics and the endpoint/contact assembly.
    struct OffsetWheelGeometry {
        double l1_m{};
        double l2_m{};
        double l3_m{};
        double b_m{};
        double d_m{};
        double r_f_m{};

        [[nodiscard]] bool isValid() const noexcept {
            return std::isfinite(l1_m) && l1_m > 0.0
                && std::isfinite(l2_m) && l2_m > 0.0
                && std::isfinite(l3_m) && l3_m > 0.0
                && std::isfinite(b_m) && b_m >= 0.0
                && std::isfinite(d_m) && d_m >= 0.0
                && std::isfinite(r_f_m) && r_f_m > 0.0;
        }
    };

    struct WheelModelParameters {
        OffsetWheelGeometry geometry{};
        std::array<Vector3, kLegCount> hip_B{};

        [[nodiscard]] bool isValid() const noexcept {
            if (!geometry.isValid()) {
                return false;
            }
            for (const Vector3& hip : hip_B) {
                if (!hip.allFinite()) {
                    return false;
                }
            }
            return true;
        }
    };

    struct ProbabilityHysteresisParameters {
        double enter_threshold{};
        double exit_threshold{};

        [[nodiscard]] bool isValid() const noexcept
        {
            return std::isfinite(enter_threshold)
                && std::isfinite(exit_threshold)
                && enter_threshold >= 0.0
                && enter_threshold <= 1.0
                && exit_threshold >= 0.0
                && exit_threshold <= 1.0
                && exit_threshold < enter_threshold;
        }
    };

}  // namespace wql
