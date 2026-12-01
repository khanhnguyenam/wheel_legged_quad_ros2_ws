#pragma once

#include <cmath>
#include <optional>

namespace wql {

struct JointPositionLimits {
    double lower_rad{};
    double upper_rad{};
};

struct JointLimits {
    double speed_rad_s{};
    double torque_nm{};
    std::optional<JointPositionLimits> position;

    [[nodiscard]] bool valid() const
    {
        return std::isfinite(speed_rad_s) && speed_rad_s > 0.0
            && std::isfinite(torque_nm) && torque_nm > 0.0
            && (!position || (std::isfinite(position->lower_rad) && std::isfinite(position->upper_rad)
                               && position->lower_rad < position->upper_rad));
    }
};

}  // namespace wql
