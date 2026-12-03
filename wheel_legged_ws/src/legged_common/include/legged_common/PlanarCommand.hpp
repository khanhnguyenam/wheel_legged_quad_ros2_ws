#pragma once

#include <cmath>

namespace wql {
// Body-frame forward and lateral speeds in m/s, yaw rate in rad/s.
struct PlanarCommand {
    double forward_mps{};
    double yaw_rad_s{};
    double lateral_mps{};
    [[nodiscard]] bool isFinite() const noexcept {
        return std::isfinite(forward_mps) && std::isfinite(yaw_rad_s) && std::isfinite(lateral_mps);
    }
};
}  // namespace wql
